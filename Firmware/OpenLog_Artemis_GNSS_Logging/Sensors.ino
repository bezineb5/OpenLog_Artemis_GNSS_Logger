//Init / begin comm with all enabled sensors
bool beginSensors()
{
  //If no sensors are available then return
  if (detectQwiicDevices() == false) //Sets Wire to 100kHz
  {
    if (settings.printMajorDebugMessages == true)
    {
      Serial.println(F("beginSensors: no qwiic devices detected!")); 
    }       
    qwiicOnline.uBlox = false;
    return (false);
  }

  setQwiicPullups(); //Just in case the pull-ups have been changed, set pullups here too
  determineMaxI2CSpeed(); //Try for 400kHz but reduce if the user has selected a slower speed

  if (qwiicAvailable.uBlox && settings.sensor_uBlox.log && ((!qwiicOnline.uBlox) || (gnssSettingsChanged == true))) // Only do this if the sensor is not online
  {
    gnssSettingsChanged = false;
    gpsSensor_ublox.setFileBufferSize(FILE_BUFFER_SIZE); // setFileBufferSize must be called _before_ .begin
    
    gpsSensor_ublox.setPacketCfgPayloadSize(MAX_PAYLOAD_SIZE > 8192 ? MAX_PAYLOAD_SIZE : 8192); // Needs to be large enough to hold a full RAWX frame

    if (settings.printGNSSDebugMessages) //Enable debug messages if desired
      gpsSensor_ublox.enableDebugging(Serial, !settings.printMinorDebugMessages);

    if (gpsSensor_ublox.begin(qwiic, settings.sensor_uBlox.ubloxI2Caddress) == true) //Wire port, Address. Default is 0x42.
    {
      // Try up to three times to get the module info
      if (getModuleInfo(1100) == false) // Try to get the module info
      {
        if (settings.printMajorDebugMessages == true)
        {
          Serial.println(F("beginSensors: first getModuleInfo call failed. Trying again...")); 
        }       
        if (getModuleInfo(1100) == false) // Try to get the module info
        {
          if (settings.printMajorDebugMessages == true)
          {
            Serial.println(F("beginSensors: second getModuleInfo call failed. Trying again...")); 
          }       
          if (getModuleInfo(1100) == false) // Try to get the module info
          {
            if (settings.printMajorDebugMessages == true)
              Serial.println(F("beginSensors: third getModuleInfo call failed! Giving up..."));
            qwiicOnline.uBlox = false;
            return (false); //Give up regardless of the debug setting
          }
        }
      }

      // Print the PROTVER
      if (settings.printMajorDebugMessages == true)
      {
        Serial.print(F("beginSensors: GNSS module found: PROTVER="));
        Serial.print(minfo.protVerMajor);
        Serial.print(F("."));
        Serial.print(minfo.protVerMinor);
        Serial.print(F(" SPG=")); //Standard Precision
        Serial.print(minfo.SPG);
        Serial.print(F(" HPG=")); //High Precision (ZED-F9P)
        Serial.print(minfo.HPG); // We can only enable RAWX on HPG and TIM modules
        Serial.print(F(" ADR=")); //Dead Reckoning (ZED-F9K)
        Serial.print(minfo.ADR);
        Serial.print(F(" UDR=")); //Untethered Dead Reckoning (NEO-M8U)
        Serial.print(minfo.UDR);
        Serial.print(F(" TIM=")); //Time sync (ZED-F9T)
        Serial.print(minfo.TIM); // We can only enable RAWX on HPG and TIM modules
        Serial.print(F(" FTS=")); //Frequency and time sync
        Serial.print(minfo.FTS); // Let's guess that we can enable RAWX on FTS modules
        Serial.print(F(" LAP=")); //Lane accurate
        Serial.print(minfo.LAP);
        Serial.print(F(" HDG=")); //Heading (ZED-F9H)
        Serial.print(minfo.HDG);
        Serial.print(F(" HPS=")); //High Precision Sensor Fusion (ZED-F9R)
        Serial.print(minfo.HPS);
        Serial.print(F(" MOD=")); //Module type
        Serial.println(minfo.mod);
      }

      //Disable all messages
      disableMessages(1100);

      //Check if any UBX messages are enabled
      bool ubxRequired = true; // UBX is always required for ACK/NACK
      //bool ubxRequired = settings.sensor_uBlox.logUBXNAVPOSECEF | settings.sensor_uBlox.logUBXNAVSTATUS | settings.sensor_uBlox.logUBXNAVDOP | settings.sensor_uBlox.logUBXNAVATT
      //  | settings.sensor_uBlox.logUBXNAVPVT | settings.sensor_uBlox.logUBXNAVODO | settings.sensor_uBlox.logUBXNAVVELECEF | settings.sensor_uBlox.logUBXNAVVELNED
      //  | settings.sensor_uBlox.logUBXNAVHPPOSECEF | settings.sensor_uBlox.logUBXNAVHPPOSLLH | settings.sensor_uBlox.logUBXNAVCLOCK
      //  | settings.sensor_uBlox.logUBXNAVRELPOSNED | settings.sensor_uBlox.logUBXRXMSFRBX | settings.sensor_uBlox.logUBXRXMRAWX | settings.sensor_uBlox.logUBXTIMTM2
      //  | settings.sensor_uBlox.logUBXESFMEAS | settings.sensor_uBlox.logUBXESFRAW | settings.sensor_uBlox.logUBXESFSTATUS | settings.sensor_uBlox.logUBXESFALG
      //  | settings.sensor_uBlox.logUBXESFINS | settings.sensor_uBlox.logUBXHNRPVT | settings.sensor_uBlox.logUBXHNRATT | settings.sensor_uBlox.logUBXHNRINS;

      //Check if any NMEA messaged are enabled
      bool nmeaRequired = settings.sensor_uBlox.logNMEADTM | settings.sensor_uBlox.logNMEAGBS
        | settings.sensor_uBlox.logNMEAGGA | settings.sensor_uBlox.logNMEAGLL | settings.sensor_uBlox.logNMEAGNS
        | settings.sensor_uBlox.logNMEAGRS | settings.sensor_uBlox.logNMEAGSA | settings.sensor_uBlox.logNMEAGST
        | settings.sensor_uBlox.logNMEAGSV | settings.sensor_uBlox.logNMEARLM | settings.sensor_uBlox.logNMEARMC
        | settings.sensor_uBlox.logNMEATXT | settings.sensor_uBlox.logNMEAVLW
        | settings.sensor_uBlox.logNMEAVTG | settings.sensor_uBlox.logNMEAZDA;

      //Set the I2C port to output the required protocols
      uint8_t requiredProtocols = 0;
      if (ubxRequired)
        requiredProtocols |= COM_TYPE_UBX;
      if (nmeaRequired)
        requiredProtocols |= COM_TYPE_NMEA;
      if (!gpsSensor_ublox.setI2COutput(requiredProtocols))
      {
        if (settings.printMajorDebugMessages == true)
          {
            Serial.println(F("beginSensors: setI2COutput failed!")); 
          }       
      }

      //Disable NMEA on UART1 if desired
      if (settings.sensor_uBlox.disableNMEAOnUART1)
      {
        if (!gpsSensor_ublox.setUART1Output(COM_TYPE_UBX))
        {
          if (settings.printMajorDebugMessages == true)
            {
              Serial.println(F("beginSensors: setUART1Output failed!")); 
            }       
        }
      }

      //Save the port configuration - causes the IO system to reset!
      gpsSensor_ublox.saveConfigSelective(VAL_CFG_SUBSEC_IOPORT);
      delay(2100);
      
      // Enable/Disable the selected constellations
      // Let's do this before we set the message rate and enable messages
      enableConstellations(2100);
      // Ensure NMEA 4.10 so Galileo shows up in GAGSV/GAGSA (persisted below)
      setNmeaVersion410(2100);
      
      //Set output rate
      gpsSensor_ublox.setMeasurementRate((uint16_t)(settings.usBetweenReadings / 1000ULL));

      // Set power mode if aggressive power management is enabled and the reading interval is greater than 1 second
      //if (settings.sensor_uBlox.aggressivePowerManagement && settings.usBetweenReadings >= 1000000ULL) {
      Serial.println(F("Setting power mode to aggressive 1Hz"));
      uint8_t powerMode = gpsSensor_ublox.getPowerSaveMode();
      Serial.printf("Current power mode: %d\r\n", powerMode);
      gpsSensor_ublox.setPowerManagement(SFE_UBLOX_PMS_MODE_AGGRESSIVE_1HZ, 0, 0);
      powerMode = gpsSensor_ublox.getPowerSaveMode();
      Serial.printf("New power mode: %d\r\n", powerMode);
      //}

      //Set the HNR rate
      gpsSensor_ublox.setHNRNavigationRate(settings.hnrNavigationRate);

      //Enable the selected messages
      enableMessages(1100);
      
      // Save message configuration to non-volatile memory so it persists across resets
      gpsSensor_ublox.saveConfiguration();

      qwiicOnline.uBlox = true;
    }
  }

  return(true);
}

//Let's see if we can find a u-blox module on the I2C bus
bool detectQwiicDevices()
{
  bool somethingDetected = false;

  qwiic.setClock(100000); //During detection, go slow

  //qwiic.setPullups(0); //Disable pull-ups as the u-blox modules have their own pull-ups (commented by PaulZC - beginQwiic does this instead)

  //Depending on what hardware is configured, the Qwiic bus may have only been turned on a few ms ago
  //Give sensors, specifically those with a low I2C address, time to turn on
  for (int i = 0; i < 750; i++) // ZED-F9P requries ~1s to turn on
  {
    checkBattery(); // Check for low battery
    delay(1);
  }

  uint8_t address = settings.sensor_uBlox.ubloxI2Caddress;
  
  qwiic.beginTransmission(address);
  if (qwiic.endTransmission() == 0)
  {
    if (settings.printMinorDebugMessages == true)
    {
      Serial.printf("detectQwiicDevices: device found at address 0x%02X\r\n", address);
    }
    SFE_UBLOX_GNSS tempGNSS;
    if (settings.printGNSSDebugMessages) //Enable debug messages if desired
      tempGNSS.enableDebugging(Serial, !settings.printMinorDebugMessages);
    if (tempGNSS.begin(qwiic, address) == true) //Wire port, address
    {
      if (settings.printMinorDebugMessages == true)
      {
        Serial.printf("detectQwiicDevices: u-blox GNSS found at address 0x%02X\r\n", address);
      }
      qwiicAvailable.uBlox = true;
      somethingDetected = true;
    }
  }

  return (somethingDetected);
}

//Hard recovery for an unresponsive GNSS module: cut the Qwiic rail the module
//runs from, let it fully discharge (the SAM-M8Q's backup supply rides the same
//rail, so this is a true cold start), power it back up, restart the I2C
//peripheral and re-detect from scratch. Probing or reconfiguring alone cannot
//revive a module that latched its I2C bus - e.g. when the MCU was reset
//mid-transaction - and removing its power is the only guaranteed fix.
//The WDT is kept fed during the power-down window so a no-data watchdog does
//not reset the MCU half way through the recovery.
void hardResetGNSS(void)
{
  if (settings.printMajorDebugMessages == true)
    Serial.println(F("GNSS recovery: hard Qwiic power cycle"));

  healthGnssPowerCycles++; //Recorded in HEALTH.CSV (gnss_pwr_cycles_total)

  qwiicOnline.uBlox = false;
  gnssDataEverReceived = false; //Re-enter the watchdog grace period until data flows again
  lastGnssDataWriteMs = millis(); //Don't insta-retrigger the stall detector while the module reboots

  qwiicPowerOff();

  unsigned long powerUpAt = millis() + 500UL; //Let the module fully discharge
  while (millis() < powerUpAt)
  {
    feedWatchdog();
    delay(10);
  }

  beginQwiic(); //Powers the rail, qwiic.begin(), pull-ups - also restarts the Artemis I2C peripheral

  unsigned long readyAt = millis() + 100UL; //Give the module a moment to boot
  while (millis() < readyAt)
  {
    feedWatchdog();
    delay(10);
  }

  beginSensors(); //Full re-detect and re-configure. Sets qwiicOnline.uBlox on success.
}

//Create a pre-allocated fixed-size file using SdFat preAllocate; pointer rewound to 0 for immediate writes
bool createPreAllocatedFile(const char* fileName, uint32_t sizeMB)
{
  if (settings.printMajorDebugMessages)
  {
    Serial.print(F("Creating pre-allocated file: "));
    Serial.print(fileName);
    Serial.print(F(" Size: "));
    Serial.print(sizeMB);
    Serial.println(F(" MB"));
  }

  uint32_t fileSizeBytes = sizeMB * 1024UL * 1024UL;
  if (fileSizeBytes < 1024UL) fileSizeBytes = 1024UL; // Guard

  // Create/Truncate and open for read/write so we can manage size and position
  if (!gnssDataFile.open(fileName, O_CREAT | O_TRUNC | O_RDWR))
  {
    if (settings.printMajorDebugMessages)
      Serial.println(F("preAlloc: open failed"));
    return false;
  }

  // Use SdFat preAllocate to reserve contiguous space and set file size
  bool ok = gnssDataFile.preAllocate(fileSizeBytes);

  if (!ok)
  {
    if (settings.printMajorDebugMessages)
      Serial.println(F("preAlloc: preAllocate failed"));
    gnssDataFile.close();
    return false;
  }

  // Rewind for writing actual data from the start
  if (!gnssDataFile.seek(0))
  {
    if (settings.printMajorDebugMessages)
      Serial.println(F("preAlloc: seek(0) failed"));
    gnssDataFile.close();
    return false;
  }

  gnssDataFile.sync();

  if (settings.printMajorDebugMessages)
    Serial.println(F("Pre-allocated file ready"));

  return true;
}

//Re-open an existing pre-allocated log file WITHOUT truncating it, and position
//the write cursor after the last real data, so logging resumes as an append.
//If the previous session shut down uncleanly (crash, brownout), the unused tail
//of the pre-allocated file is still padded with zeros: that padding is trimmed
//back (in 512-byte sectors, but only if the run is at least 4 KB so genuine
//trailing zero bytes in real data are never cut) and logging then continues
//exactly where the data left off. A file whose contents are entirely padding is
//re-used from the start.
bool reopenPreAllocatedFile(const char* fileName)
{
  if (settings.printMajorDebugMessages)
  {
    Serial.print(F("Re-opening existing log file (append): "));
    Serial.println(fileName);
  }

  //Open without O_TRUNC so the existing data survives
  if (!gnssDataFile.open(fileName, O_RDWR))
  {
    if (settings.printMajorDebugMessages)
      Serial.println(F("preAlloc: reopen failed"));
    return false;
  }

  uint32_t size = gnssDataFile.fileSize();

  //Count trailing 512-byte sectors that are entirely zero (the padding)
  uint8_t buf[512];
  uint32_t pos = size;
  uint32_t zeroSectors = 0;
  while (pos >= sizeof(buf))
  {
    pos -= sizeof(buf);
    if (gnssDataFile.seek(pos) == false)
      break;
    if (gnssDataFile.read(buf, sizeof(buf)) != (int)sizeof(buf))
      break;
    bool allZero = true;
    for (uint16_t i = 0; i < sizeof(buf); i++)
    {
      if (buf[i] != 0)
      {
        allZero = false;
        break;
      }
    }
    if (allZero == false)
      break;
    zeroSectors++;
  }

  //Trim the padding away - but only a run of at least 4 KB (8 sectors)
  uint32_t paddingBytes = 0;
  if (zeroSectors >= 8)
    paddingBytes = zeroSectors * sizeof(buf);

  uint32_t dataEnd = size - paddingBytes;
  if (paddingBytes > 0)
  {
    if (settings.printMajorDebugMessages)
    {
      Serial.print(F("Trimming "));
      Serial.print(paddingBytes);
      Serial.println(F(" bytes of pre-allocated padding"));
    }
    if (gnssDataFile.truncate(dataEnd) == false)
    {
      gnssDataFile.close();
      return false;
    }
  }

  //Position the write cursor after the real data
  if (gnssDataFile.seek(dataEnd) == false)
  {
    gnssDataFile.close();
    return false;
  }

  gnssDataFile.sync();

  if (settings.printMajorDebugMessages)
    Serial.println(F("Pre-allocated file re-opened for append"));

  return true;
}

//Check if we've reached the end of the pre-allocated file
bool shouldRotatePreAllocatedFile()
{
  if (!settings.usePreAllocatedFiles)
    return false;
    
  // Don't check if file is not open or logging is not active
  if (!online.dataLogging || !online.microSD || !gnssDataFile.isOpen())
    return false;
    
  // Check if we're near the end of the file
  uint32_t currentPosition = 0;
  uint32_t fileSize = settings.preAllocatedFileSizeMB * 1024 * 1024;
  
  // Get current position
  currentPosition = gnssDataFile.curPosition();
  
  // Rotate when we're within 1KB of the end
  return (currentPosition >= (fileSize - 1024));
}

//Check if it's time to rotate the log file based on the configured interval
//Note: lastRotationTime/timeInitialized are reset by rotateLogFileIfNeeded() after ANY rotation
// (size-based or time-based) so the time timer restarts with each new file.
static uint32_t lastRotationTime = 0;
static bool timeInitialized = false;

bool shouldRotateLogFile()
{
  if (!settings.enableAutomaticFileRotation || settings.fileRotationIntervalMinutes == 0)
    return false;
    
  // Don't rotate during critical operations
  if (!online.dataLogging || !online.microSD)
    return false;
    
  uint32_t currentTime = millis() / 60000; // Convert to minutes
  
  // If this is the first check, initialize the rotation time
  if (!timeInitialized)
  {
    lastRotationTime = currentTime;
    timeInitialized = true;
    return false;
  }
  
  // Handle millis() overflow (occurs every ~49 days)
  uint32_t timeSinceLastRotation;
  if (currentTime >= lastRotationTime)
  {
    timeSinceLastRotation = currentTime - lastRotationTime;
  }
  else
  {
    // Handle overflow case
    timeSinceLastRotation = (0xFFFFFFFF / 60000) - lastRotationTime + currentTime;
  }
  
  if (timeSinceLastRotation >= settings.fileRotationIntervalMinutes)
  {
    lastRotationTime = currentTime; // Update for next rotation
    return true;
  }
  
  return false;
}

//Check if we need to rotate the file (time-based or size-based)
bool shouldRotateFile()
{
  // Don't rotate if logging is not active
  if (!online.dataLogging || !online.microSD)
    return false;
    
  // Don't rotate during critical file operations
  static bool criticalOperationInProgress = false;
  if (criticalOperationInProgress)
    return false;
    
  // Check pre-allocated file size first (higher priority)
  if (shouldRotatePreAllocatedFile())
  {
    if (settings.printMajorDebugMessages)
    {
      Serial.println(F("File rotation triggered: reached end of pre-allocated file"));
    }
    return true;
  }
  
  // Check time-based rotation
  return shouldRotateLogFile();
}

//Rotate the log file and update the timestamp
void rotateLogFileIfNeeded()
{
  // Prevent multiple simultaneous rotations
  static bool rotationInProgress = false;
  
  if (rotationInProgress)
    return;
    
  if (shouldRotateFile())
  {
    rotationInProgress = true;
    
    if (settings.printMajorDebugMessages)
    {
      Serial.println(F("Automatic file rotation triggered"));
    }
    
    openNewLogFile();
    
    // Reset the time-based rotation timer after ANY rotation (size-based or time-based).
    // Without this, a size-based rotation leaves lastRotationTime stale, causing the
    // time-based rotation to fire prematurely on the next file (producing tiny files).
    lastRotationTime = millis() / 60000;
    timeInitialized = true;
    
    if (settings.printMajorDebugMessages)
    {
      Serial.print(F("File rotated. Next rotation in "));
      Serial.print(settings.fileRotationIntervalMinutes);
      Serial.println(F(" minutes"));
    }
    
    rotationInProgress = false;
  }
}

//Close the current log file and open a new one
//This should probably be defined in OpenLog_Artemis_GNSS_Logging as it involves files
//but it is defined here as it is u-blox-specific
void openNewLogFile()
{
  if (settings.logData && settings.sensor_uBlox.log && online.microSD && online.dataLogging) //If we are logging
  {
    if (qwiicAvailable.uBlox && qwiicOnline.uBlox) //If the u-blox is available and logging
    {
      //Disable all messages
      disableMessages(1100);
      //Using a maxWait of zero means we don't wait for the ACK/NACK
      //and success will always be false (sendCommand returns SFE_UBLOX_STATUS_SUCCESS not SFE_UBLOX_STATUS_DATA_SENT)

      //We've waited long enough for the last of the data to come in
      //so now we can close the current file and open a new one
      Serial.print(F("Closing: "));
      Serial.println(gnssDataFileName);
      closeDataFileGracefully(2100);

      strcpy(gnssDataFileName, findNextAvailableLog(settings.nextDataLogNumber, "dataLog"));

      // Create the new file - either pre-allocated or normal
      bool fileCreated = false;
      if (settings.usePreAllocatedFiles)
      {
        fileCreated = createPreAllocatedFile(gnssDataFileName, settings.preAllocatedFileSizeMB);
      }
      else
      {
        // O_CREAT - create the file if it does not exist
        // O_APPEND - seek to the end of the file prior to each write
        // O_WRITE - open for write
        fileCreated = gnssDataFile.open(gnssDataFileName, O_CREAT | O_APPEND | O_WRITE);
      }

      if (fileCreated == false)
      {
        if (settings.printMajorDebugMessages == true)
        {
          Serial.println(F("openNewLogFile: failed to create new sensor data file"));
        }       
        
        online.dataLogging = false;
        return;
      }

      updateDataFileCreate(&gnssDataFile); //Update the file create time stamp

      healthMarkSessionOpen(gnssDataFileName);
      healthBreadcrumb.phase = HEALTH_PHASE_LOOP;

      //(Re)Enable the selected messages
      enableMessages(1100);
      
      // Save message configuration to non-volatile memory so it persists across file rotations
      gpsSensor_ublox.saveConfiguration();
    }
  }
}

//Close the current log file and do not open a new one
//This should probably be defined in OpenLog_Artemis_GNSS_Logging as it involves files
//but it is defined here as it is u-blox-specific
void closeLogFile()
{
  if (settings.logData && settings.sensor_uBlox.log && online.microSD && online.dataLogging) //If we are logging
  {
    if (qwiicAvailable.uBlox && qwiicOnline.uBlox) //If the u-blox is available and logging
    {
      //Disable all messages
      disableMessages(1100);
      //Using a maxWait of zero means we don't wait for the ACK/NACK
      //and success will always be false (sendCommand returns SFE_UBLOX_STATUS_SUCCESS not SFE_UBLOX_STATUS_DATA_SENT)

      //We've waited long enough for the last of the data to come in
      //so now we can close the current file and open a new one
      Serial.print(F("Closing: "));
      Serial.println(gnssDataFileName);
      closeDataFileGracefully(2100);
    }
  }
}

//Close the current log file and then reset the GNSS
void resetGNSS()
{
  if (settings.logData && settings.sensor_uBlox.log && online.microSD && online.dataLogging) //If we are logging
  {
    if (qwiicAvailable.uBlox && qwiicOnline.uBlox) //If the u-blox is available and logging
    {
      //Disable all messages
      disableMessages(1100);
      //Using a maxWait of zero means we don't wait for the ACK/NACK
      //and success will always be false (sendCommand returns SFE_UBLOX_STATUS_SUCCESS not SFE_UBLOX_STATUS_DATA_SENT)

      //We've waited long enough for the last of the data to come in
      //so now we can close the current file and open a new one
      Serial.print(F("Closing: "));
      Serial.println(gnssDataFileName);
      closeDataFileGracefully(2100);

      //Reset the GNSS
      gpsSensor_ublox.factoryDefault(2100);

      //Wait 5 secs
      Serial.print(F("GNSS has been reset. Waiting 5 seconds."));
      for (int i = 0; i < 5; i++)
      {
        for (int j = 0; j < 1000; j++)
        {
          checkBattery(); // Check for low battery
          delay(1);
        }
        Serial.print(F("."));
      }
    }
  }
}

void disableMessages(uint16_t maxWait)
{
  //gpsSensor_ublox.setAutoNAVPOSECEFcallback(&callbackNAVPOSECEF, maxWait);
  gpsSensor_ublox.setAutoNAVPOSECEFrate(0, false, maxWait);
  gpsSensor_ublox.logNAVPOSECEF(false);

  //gpsSensor_ublox.setAutoNAVSTATUScallback(&callbackNAVSTATUS, maxWait);
  gpsSensor_ublox.setAutoNAVSTATUSrate(0, false, maxWait);
  gpsSensor_ublox.logNAVSTATUS(false);

  //gpsSensor_ublox.setAutoDOPcallback(&callbackNAVDOP, maxWait);
  gpsSensor_ublox.setAutoDOPrate(0, false, maxWait);
  gpsSensor_ublox.logNAVDOP(false);

  //gpsSensor_ublox.setAutoNAVATTcallback(&callbackNAVATT, maxWait);
  gpsSensor_ublox.setAutoNAVATTrate(0, false, maxWait);
  gpsSensor_ublox.logNAVATT(false);

  //gpsSensor_ublox.setAutoPVTcallback(&callbackNAVPVT, maxWait);
  gpsSensor_ublox.setAutoPVTrate(0, false, maxWait);
  gpsSensor_ublox.logNAVPVT(false);

  //gpsSensor_ublox.setAutoNAVODOcallback(&callbackNAVODO, maxWait);
  gpsSensor_ublox.setAutoNAVODOrate(0, false, maxWait);
  gpsSensor_ublox.logNAVODO(false);

  //gpsSensor_ublox.setAutoNAVVELECEFcallback(&callbackNAVVELECEF, maxWait);
  gpsSensor_ublox.setAutoNAVVELECEFrate(0, false, maxWait);
  gpsSensor_ublox.logNAVVELECEF(false);

  //gpsSensor_ublox.setAutoNAVVELNEDcallback(&callbackNAVVELNED, maxWait);
  gpsSensor_ublox.setAutoNAVVELNEDrate(0, false, maxWait);
  gpsSensor_ublox.logNAVVELNED(false);

  //gpsSensor_ublox.setAutoNAVHPPOSECEFcallback(&callbackNAVHPPOSECEF, maxWait);
  gpsSensor_ublox.setAutoNAVHPPOSECEFrate(0, false, maxWait);
  gpsSensor_ublox.logNAVHPPOSECEF(false);

  //gpsSensor_ublox.setAutoHPPOSLLHcallback(&callbackNAVHPPOSLLH, maxWait);
  gpsSensor_ublox.setAutoHPPOSLLHrate(0, false, maxWait);
  gpsSensor_ublox.logNAVHPPOSLLH(false);

  //gpsSensor_ublox.setAutoNAVCLOCKcallback(&callbackNAVCLOCK, maxWait);
  gpsSensor_ublox.setAutoNAVCLOCKrate(0, false, maxWait);
  gpsSensor_ublox.logNAVCLOCK(false);

  //gpsSensor_ublox.setAutoRELPOSNEDcallback(&callbackNAVRELPOSNED, maxWait);
  gpsSensor_ublox.setAutoRELPOSNEDrate(0, false, maxWait);
  gpsSensor_ublox.logNAVRELPOSNED(false);

  //gpsSensor_ublox.setAutoRXMSFRBXcallback(&callbackRXMSFRBX, maxWait);
  gpsSensor_ublox.setAutoRXMSFRBXrate(0, false, maxWait);
  gpsSensor_ublox.logRXMSFRBX(false);

  //gpsSensor_ublox.setAutoRXMRAWXcallback(&callbackRXMRAWX, maxWait);
  gpsSensor_ublox.setAutoRXMRAWXrate(0, false, maxWait);
  gpsSensor_ublox.logRXMRAWX(false);
  gpsSensor_ublox.disableUBX7Fcheck(false);

  //gpsSensor_ublox.setAutoTIMTM2callback(&callbackTIMTM2, maxWait);
  gpsSensor_ublox.setAutoTIMTM2rate(0, false, maxWait);
  gpsSensor_ublox.logTIMTM2(false);

  //gpsSensor_ublox.setAutoESFALGcallback(&callbackESFALG, maxWait);
  gpsSensor_ublox.setAutoESFALGrate(0, false, maxWait);
  gpsSensor_ublox.logESFALG(false);

  //gpsSensor_ublox.setAutoESFINScallback(&callbackESFINS, maxWait);
  gpsSensor_ublox.setAutoESFINSrate(0, false, maxWait);
  gpsSensor_ublox.logESFINS(false);

  //gpsSensor_ublox.setAutoESFMEAScallback(&callbackESFMEAS, maxWait);
  gpsSensor_ublox.setAutoESFMEASrate(0, false, maxWait);
  gpsSensor_ublox.logESFMEAS(false);

  //gpsSensor_ublox.setAutoESFRAWcallback(&callbackESFRAW, maxWait);
  gpsSensor_ublox.setAutoESFRAWrate(0, false, maxWait);
  gpsSensor_ublox.logESFRAW(false);

  //gpsSensor_ublox.setAutoESFSTATUScallback(&callbackESFSTATUS, maxWait);
  gpsSensor_ublox.setAutoESFSTATUSrate(0, false, maxWait);
  gpsSensor_ublox.logESFSTATUS(false);

  //gpsSensor_ublox.setAutoHNRPVTcallback(&callbackHNRPVT, maxWait);
  gpsSensor_ublox.setAutoHNRPVTrate(0, false, maxWait);
  gpsSensor_ublox.logHNRPVT(false);

  //gpsSensor_ublox.setAutoHNRATTcallback(&callbackHNRATT, maxWait);
  gpsSensor_ublox.setAutoHNRATTrate(0, false, maxWait);
  gpsSensor_ublox.logHNRATT(false);

  //gpsSensor_ublox.setAutoHNRINScallback(&callbackHNRINS, maxWait);
  gpsSensor_ublox.setAutoHNRINSrate(0, false, maxWait);
  gpsSensor_ublox.logHNRINS(false);

  gpsSensor_ublox.disableNMEAMessage(UBX_NMEA_DTM, COM_PORT_I2C, maxWait);
  gpsSensor_ublox.disableNMEAMessage(UBX_NMEA_GBS, COM_PORT_I2C, maxWait);
  gpsSensor_ublox.disableNMEAMessage(UBX_NMEA_GGA, COM_PORT_I2C, maxWait);
  gpsSensor_ublox.disableNMEAMessage(UBX_NMEA_GLL, COM_PORT_I2C, maxWait);
  gpsSensor_ublox.disableNMEAMessage(UBX_NMEA_GNS, COM_PORT_I2C, maxWait);
  gpsSensor_ublox.disableNMEAMessage(UBX_NMEA_GRS, COM_PORT_I2C, maxWait);
  gpsSensor_ublox.disableNMEAMessage(UBX_NMEA_GSA, COM_PORT_I2C, maxWait);
  gpsSensor_ublox.disableNMEAMessage(UBX_NMEA_GST, COM_PORT_I2C, maxWait);
  gpsSensor_ublox.disableNMEAMessage(UBX_NMEA_GSV, COM_PORT_I2C, maxWait);
  gpsSensor_ublox.disableNMEAMessage(UBX_NMEA_RLM, COM_PORT_I2C, maxWait);
  gpsSensor_ublox.disableNMEAMessage(UBX_NMEA_RMC, COM_PORT_I2C, maxWait);
  gpsSensor_ublox.disableNMEAMessage(UBX_NMEA_TXT, COM_PORT_I2C, maxWait);
  gpsSensor_ublox.disableNMEAMessage(UBX_NMEA_VLW, COM_PORT_I2C, maxWait);
  gpsSensor_ublox.disableNMEAMessage(UBX_NMEA_VTG, COM_PORT_I2C, maxWait);
  gpsSensor_ublox.disableNMEAMessage(UBX_NMEA_ZDA, COM_PORT_I2C, maxWait);
  gpsSensor_ublox.setNMEALoggingMask(0);
}

void enableMessages(uint16_t maxWait)
{
  gpsSensor_ublox.setAutoNAVPOSECEFcallback(&callbackNAVPOSECEF, maxWait);
  gpsSensor_ublox.logNAVPOSECEF(settings.sensor_uBlox.logUBXNAVPOSECEF > 0 ? true : false);
  gpsSensor_ublox.setAutoNAVPOSECEFrate(settings.sensor_uBlox.logUBXNAVPOSECEF, false, maxWait);

  gpsSensor_ublox.setAutoNAVSTATUScallback(&callbackNAVSTATUS, maxWait);
  gpsSensor_ublox.logNAVSTATUS(settings.sensor_uBlox.logUBXNAVSTATUS > 0 ? true : false);
  gpsSensor_ublox.setAutoNAVSTATUSrate(settings.sensor_uBlox.logUBXNAVSTATUS, false, maxWait);

  gpsSensor_ublox.setAutoDOPcallback(&callbackNAVDOP, maxWait);
  gpsSensor_ublox.logNAVDOP(settings.sensor_uBlox.logUBXNAVDOP > 0 ? true : false);
  gpsSensor_ublox.setAutoDOPrate(settings.sensor_uBlox.logUBXNAVDOP, false, maxWait);

  gpsSensor_ublox.setAutoNAVATTcallback(&callbackNAVATT, maxWait);
  gpsSensor_ublox.logNAVATT(settings.sensor_uBlox.logUBXNAVATT > 0 ? true : false);
  gpsSensor_ublox.setAutoNAVATTrate(settings.sensor_uBlox.logUBXNAVATT, false, maxWait);

  gpsSensor_ublox.setAutoPVTcallback(&callbackNAVPVT, maxWait);
  gpsSensor_ublox.logNAVPVT(settings.sensor_uBlox.logUBXNAVPVT > 0 ? true : false);
  gpsSensor_ublox.setAutoPVTrate(settings.sensor_uBlox.logUBXNAVPVT, false, maxWait);

  gpsSensor_ublox.setAutoNAVODOcallback(&callbackNAVODO, maxWait);
  gpsSensor_ublox.logNAVODO(settings.sensor_uBlox.logUBXNAVODO > 0 ? true : false);
  gpsSensor_ublox.setAutoNAVODOrate(settings.sensor_uBlox.logUBXNAVODO, false, maxWait);

  //NAV-SAT: per-satellite info with gnssId - lets us see Galileo (gnssId 2)
  //satellites directly in the .ubx log, independent of NMEA GSV/GSA output
  gpsSensor_ublox.setAutoNAVSATcallback(&callbackNAVSAT, maxWait);
  gpsSensor_ublox.logNAVSAT(settings.sensor_uBlox.logUBXNAVSAT > 0 ? true : false);
  gpsSensor_ublox.setAutoNAVSATrate(settings.sensor_uBlox.logUBXNAVSAT, false, maxWait);

  gpsSensor_ublox.setAutoNAVVELECEFcallback(&callbackNAVVELECEF, maxWait);
  gpsSensor_ublox.logNAVVELECEF(settings.sensor_uBlox.logUBXNAVVELECEF > 0 ? true : false);
  gpsSensor_ublox.setAutoNAVVELECEFrate(settings.sensor_uBlox.logUBXNAVVELECEF, false, maxWait);

  gpsSensor_ublox.setAutoNAVVELNEDcallback(&callbackNAVVELNED, maxWait);
  gpsSensor_ublox.logNAVVELNED(settings.sensor_uBlox.logUBXNAVVELNED > 0 ? true : false);
  gpsSensor_ublox.setAutoNAVVELNEDrate(settings.sensor_uBlox.logUBXNAVVELNED, false, maxWait);

  gpsSensor_ublox.setAutoNAVHPPOSECEFcallback(&callbackNAVHPPOSECEF, maxWait);
  gpsSensor_ublox.logNAVHPPOSECEF(settings.sensor_uBlox.logUBXNAVHPPOSECEF > 0 ? true : false);
  gpsSensor_ublox.setAutoNAVHPPOSECEFrate(settings.sensor_uBlox.logUBXNAVHPPOSECEF, false, maxWait);

  gpsSensor_ublox.setAutoHPPOSLLHcallback(&callbackNAVHPPOSLLH, maxWait);
  gpsSensor_ublox.logNAVHPPOSLLH(settings.sensor_uBlox.logUBXNAVHPPOSLLH > 0 ? true : false);
  gpsSensor_ublox.setAutoHPPOSLLHrate(settings.sensor_uBlox.logUBXNAVHPPOSLLH, false, maxWait);

  gpsSensor_ublox.setAutoNAVCLOCKcallback(&callbackNAVCLOCK, maxWait);
  gpsSensor_ublox.logNAVCLOCK(settings.sensor_uBlox.logUBXNAVCLOCK > 0 ? true : false);
  gpsSensor_ublox.setAutoNAVCLOCKrate(settings.sensor_uBlox.logUBXNAVCLOCK, false, maxWait);

  gpsSensor_ublox.setAutoRELPOSNEDcallback(&callbackNAVRELPOSNED, maxWait);
  gpsSensor_ublox.logNAVRELPOSNED(settings.sensor_uBlox.logUBXNAVRELPOSNED > 0 ? true : false);
  gpsSensor_ublox.setAutoRELPOSNEDrate(settings.sensor_uBlox.logUBXNAVRELPOSNED, false, maxWait);

  gpsSensor_ublox.setAutoRXMSFRBXcallback(&callbackRXMSFRBX, maxWait);
  gpsSensor_ublox.logRXMSFRBX(settings.sensor_uBlox.logUBXRXMSFRBX > 0 ? true : false);
  gpsSensor_ublox.setAutoRXMSFRBXrate(settings.sensor_uBlox.logUBXRXMSFRBX, false, maxWait);

  gpsSensor_ublox.disableUBX7Fcheck(settings.sensor_uBlox.logUBXRXMRAWX > 0 ? true : false); // RAWX data can legitimately contain 0x7F, so we need to disable the "7F" check in checkUbloxI2C
  gpsSensor_ublox.setAutoRXMRAWXcallback(&callbackRXMRAWX, maxWait);
  gpsSensor_ublox.logRXMRAWX(settings.sensor_uBlox.logUBXRXMRAWX > 0 ? true : false);
  gpsSensor_ublox.setAutoRXMRAWXrate(settings.sensor_uBlox.logUBXRXMRAWX, false, maxWait);

  gpsSensor_ublox.setAutoTIMTM2callback(&callbackTIMTM2, maxWait);
  gpsSensor_ublox.logTIMTM2(settings.sensor_uBlox.logUBXTIMTM2 > 0 ? true : false);
  gpsSensor_ublox.setAutoTIMTM2rate(settings.sensor_uBlox.logUBXTIMTM2, false, maxWait);

  gpsSensor_ublox.setAutoESFALGcallback(&callbackESFALG, maxWait);
  gpsSensor_ublox.logESFALG(settings.sensor_uBlox.logUBXESFALG > 0 ? true : false);
  gpsSensor_ublox.setAutoESFALGrate(settings.sensor_uBlox.logUBXESFALG, false, maxWait);

  gpsSensor_ublox.setAutoESFINScallback(&callbackESFINS, maxWait);
  gpsSensor_ublox.logESFINS(settings.sensor_uBlox.logUBXESFINS > 0 ? true : false);
  gpsSensor_ublox.setAutoESFINSrate(settings.sensor_uBlox.logUBXESFINS, false, maxWait);

  gpsSensor_ublox.setAutoESFMEAScallback(&callbackESFMEAS, maxWait);
  gpsSensor_ublox.logESFMEAS(settings.sensor_uBlox.logUBXESFMEAS > 0 ? true : false);
  gpsSensor_ublox.setAutoESFMEASrate(settings.sensor_uBlox.logUBXESFMEAS, false, maxWait);

  gpsSensor_ublox.setAutoESFRAWcallback(&callbackESFRAW, maxWait);
  gpsSensor_ublox.logESFRAW(settings.sensor_uBlox.logUBXESFRAW > 0 ? true : false);
  gpsSensor_ublox.setAutoESFRAWrate(settings.sensor_uBlox.logUBXESFRAW, false, maxWait);

  gpsSensor_ublox.setAutoESFSTATUScallback(&callbackESFSTATUS, maxWait);
  gpsSensor_ublox.logESFSTATUS(settings.sensor_uBlox.logUBXESFSTATUS > 0 ? true : false);
  gpsSensor_ublox.setAutoESFSTATUSrate(settings.sensor_uBlox.logUBXESFSTATUS, false, maxWait);

  gpsSensor_ublox.setAutoHNRPVTcallback(&callbackHNRPVT, maxWait);
  gpsSensor_ublox.logHNRPVT(settings.sensor_uBlox.logUBXHNRPVT > 0 ? true : false);
  gpsSensor_ublox.setAutoHNRPVTrate(settings.sensor_uBlox.logUBXHNRPVT, false, maxWait);

  gpsSensor_ublox.setAutoHNRATTcallback(&callbackHNRATT, maxWait);
  gpsSensor_ublox.logHNRATT(settings.sensor_uBlox.logUBXHNRATT > 0 ? true : false);
  gpsSensor_ublox.setAutoHNRATTrate(settings.sensor_uBlox.logUBXHNRATT, false, maxWait);

  gpsSensor_ublox.setAutoHNRINScallback(&callbackHNRINS, maxWait);
  gpsSensor_ublox.logHNRINS(settings.sensor_uBlox.logUBXHNRINS > 0 ? true : false);
  gpsSensor_ublox.setAutoHNRINSrate(settings.sensor_uBlox.logUBXHNRINS, false, maxWait);

  uint32_t nmeaMessages = 0;

  if (settings.sensor_uBlox.logNMEADTM > 0)
  {
    nmeaMessages |= SFE_UBLOX_FILTER_NMEA_DTM;
    gpsSensor_ublox.enableNMEAMessage(UBX_NMEA_DTM, COM_PORT_I2C, settings.sensor_uBlox.logNMEADTM, maxWait);
  }
  else
  {
    gpsSensor_ublox.disableNMEAMessage(UBX_NMEA_DTM, COM_PORT_I2C, maxWait);
  }

  if (settings.sensor_uBlox.logNMEAGBS > 0)
  {
    nmeaMessages |= SFE_UBLOX_FILTER_NMEA_GBS;
    gpsSensor_ublox.enableNMEAMessage(UBX_NMEA_GBS, COM_PORT_I2C, settings.sensor_uBlox.logNMEAGBS, maxWait);
  }
  else
  {
    gpsSensor_ublox.disableNMEAMessage(UBX_NMEA_GBS, COM_PORT_I2C, maxWait);
  }

  if (settings.sensor_uBlox.logNMEAGGA > 0)
  {
    nmeaMessages |= SFE_UBLOX_FILTER_NMEA_GGA;
    gpsSensor_ublox.enableNMEAMessage(UBX_NMEA_GGA, COM_PORT_I2C, settings.sensor_uBlox.logNMEAGGA, maxWait);
  }
  else
  {
    gpsSensor_ublox.disableNMEAMessage(UBX_NMEA_GGA, COM_PORT_I2C, maxWait);
  }

  if (settings.sensor_uBlox.logNMEAGLL > 0)
  {
    nmeaMessages |= SFE_UBLOX_FILTER_NMEA_GLL;
    gpsSensor_ublox.enableNMEAMessage(UBX_NMEA_GLL, COM_PORT_I2C, settings.sensor_uBlox.logNMEAGLL, maxWait);
  }
  else
  {
    gpsSensor_ublox.disableNMEAMessage(UBX_NMEA_GLL, COM_PORT_I2C, maxWait);
  }

  if (settings.sensor_uBlox.logNMEAGNS > 0)
  {
    nmeaMessages |= SFE_UBLOX_FILTER_NMEA_GNS;
    gpsSensor_ublox.enableNMEAMessage(UBX_NMEA_GNS, COM_PORT_I2C, settings.sensor_uBlox.logNMEAGNS, maxWait);
  }
  else
  {
    gpsSensor_ublox.disableNMEAMessage(UBX_NMEA_GNS, COM_PORT_I2C, maxWait);
  }

  if (settings.sensor_uBlox.logNMEAGRS > 0)
  {
    nmeaMessages |= SFE_UBLOX_FILTER_NMEA_GRS;
    gpsSensor_ublox.enableNMEAMessage(UBX_NMEA_GRS, COM_PORT_I2C, settings.sensor_uBlox.logNMEAGRS, maxWait);
  }
  else
  {
    gpsSensor_ublox.disableNMEAMessage(UBX_NMEA_GRS, COM_PORT_I2C, maxWait);
  }

  if (settings.sensor_uBlox.logNMEAGSA > 0)
  {
    nmeaMessages |= SFE_UBLOX_FILTER_NMEA_GSA;
    gpsSensor_ublox.enableNMEAMessage(UBX_NMEA_GSA, COM_PORT_I2C, settings.sensor_uBlox.logNMEAGSA, maxWait);
  }
  else
  {
    gpsSensor_ublox.disableNMEAMessage(UBX_NMEA_GSA, COM_PORT_I2C, maxWait);
  }

  if (settings.sensor_uBlox.logNMEAGST > 0)
  {
    nmeaMessages |= SFE_UBLOX_FILTER_NMEA_GST;
    gpsSensor_ublox.enableNMEAMessage(UBX_NMEA_GST, COM_PORT_I2C, settings.sensor_uBlox.logNMEAGST, maxWait);
  }
  else
  {
    gpsSensor_ublox.disableNMEAMessage(UBX_NMEA_GST, COM_PORT_I2C, maxWait);
  }

  if (settings.sensor_uBlox.logNMEAGSV > 0)
  {
    nmeaMessages |= SFE_UBLOX_FILTER_NMEA_GSV;
    gpsSensor_ublox.enableNMEAMessage(UBX_NMEA_GSV, COM_PORT_I2C, settings.sensor_uBlox.logNMEAGSV, maxWait);
  }
  else
  {
    gpsSensor_ublox.disableNMEAMessage(UBX_NMEA_GSV, COM_PORT_I2C, maxWait);
  }

  if (settings.sensor_uBlox.logNMEARLM > 0)
  {
    nmeaMessages |= SFE_UBLOX_FILTER_NMEA_RLM;
    gpsSensor_ublox.enableNMEAMessage(UBX_NMEA_RLM, COM_PORT_I2C, settings.sensor_uBlox.logNMEARLM, maxWait);
  }
  else
  {
    gpsSensor_ublox.disableNMEAMessage(UBX_NMEA_RLM, COM_PORT_I2C, maxWait);
  }

  if (settings.sensor_uBlox.logNMEARMC > 0)
  {
    nmeaMessages |= SFE_UBLOX_FILTER_NMEA_RMC;
    gpsSensor_ublox.enableNMEAMessage(UBX_NMEA_RMC, COM_PORT_I2C, settings.sensor_uBlox.logNMEARMC, maxWait);
  }
  else
  {
    gpsSensor_ublox.disableNMEAMessage(UBX_NMEA_RMC, COM_PORT_I2C, maxWait);
  }

  if (settings.sensor_uBlox.logNMEATXT > 0)
  {
    nmeaMessages |= SFE_UBLOX_FILTER_NMEA_TXT;
    gpsSensor_ublox.enableNMEAMessage(UBX_NMEA_TXT, COM_PORT_I2C, settings.sensor_uBlox.logNMEATXT, maxWait);
  }
  else
  {
    gpsSensor_ublox.disableNMEAMessage(UBX_NMEA_TXT, COM_PORT_I2C, maxWait);
  }

  if (settings.sensor_uBlox.logNMEAVLW > 0)
  {
    nmeaMessages |= SFE_UBLOX_FILTER_NMEA_VLW;
    gpsSensor_ublox.enableNMEAMessage(UBX_NMEA_VLW, COM_PORT_I2C, settings.sensor_uBlox.logNMEAVLW, maxWait);
  }
  else
  {
    gpsSensor_ublox.disableNMEAMessage(UBX_NMEA_VLW, COM_PORT_I2C, maxWait);
  }

  if (settings.sensor_uBlox.logNMEAVTG > 0)
  {
    nmeaMessages |= SFE_UBLOX_FILTER_NMEA_VTG;
    gpsSensor_ublox.enableNMEAMessage(UBX_NMEA_VTG, COM_PORT_I2C, settings.sensor_uBlox.logNMEAVTG, maxWait);
  }
  else
  {
    gpsSensor_ublox.disableNMEAMessage(UBX_NMEA_VTG, COM_PORT_I2C, maxWait);
  }

  if (settings.sensor_uBlox.logNMEAZDA > 0)
  {
    nmeaMessages |= SFE_UBLOX_FILTER_NMEA_ZDA;
    gpsSensor_ublox.enableNMEAMessage(UBX_NMEA_ZDA, COM_PORT_I2C, settings.sensor_uBlox.logNMEAZDA, maxWait);
  }
  else
  {
    gpsSensor_ublox.disableNMEAMessage(UBX_NMEA_ZDA, COM_PORT_I2C, maxWait);
  }

  gpsSensor_ublox.setNMEALoggingMask(nmeaMessages);
}

//Result codes recorded in healthGnssCfgResult (visible in HEALTH.CSV)
#define GNSS_CFG_NOT_ATTEMPTED  0
#define GNSS_CFG_POLL_FAILED    1
#define GNSS_CFG_MALFORMED      2
#define GNSS_CFG_MISSING_BLOCKS 3
#define GNSS_CFG_OVER_LIMIT     4
#define GNSS_CFG_ACKED          5
#define GNSS_CFG_WRITE_FAILED   6

//Poll UBX-MON-GNSS (0x0A 0x28) and return the module's max number of
//concurrently trackable GNSS (the 'simultaneous' byte: 3 on SAM-M8Q,
//4 on M9/M10). Returns 0 if the poll fails. MON polls are answered
//immediately (no ACK wait), so this is fast unlike CFG polls.
uint8_t readMaxConcurrentGnss(uint16_t maxWait)
{
  customCfg.cls = 0x0A; //UBX-MON
  customCfg.id  = 0x28; //UBX-MON-GNSS
  customCfg.len = 0;    //poll
  customCfg.startingSpot = 0;
  if (gpsSensor_ublox.sendCommand(&customCfg, maxWait) != SFE_UBLOX_STATUS_DATA_RECEIVED)
    return (0);
  //MON-GNSS payload is a fixed 8 bytes: version, supported, default, enabled, simultaneous, res, res, res
  healthMonSupported = customPayload[1];
  healthMonEnabled = customPayload[3];
  healthGnssSimultaneous = customPayload[4];
  return (customPayload[4]); //simultaneous = max concurrent GNSS
}

//Poll UBX-CFG-GNSS once and return the enable-bit mask (bit per u-blox gnssId:
//GPS=0, SBAS=1, GAL=2, BDS=3, IMES=4, QZSS=5, GLO=6). On success the raw
//payload is left in customPayload with customCfg.len = received length.
//Note: in lib 2.2.x a CFG poll is not ACKed, so sendCommand only returns
//SFE_UBLOX_STATUS_DATA_RECEIVED after the full maxWait timeout - one call.
uint8_t pollGnssEnabledMask(uint16_t maxWait)
{
  customCfg.cls = 0x06; //UBX-CFG
  customCfg.id  = 0x3E; //UBX-CFG-GNSS
  customCfg.len = 0;    //poll
  customCfg.startingSpot = 0;
  if (gpsSensor_ublox.sendCommand(&customCfg, maxWait) != SFE_UBLOX_STATUS_DATA_RECEIVED)
    return (0);
  uint8_t mask = 0;
  uint8_t numBlocks = customPayload[3];
  //Do not trust customCfg.len after a poll in lib 2.2.x - recompute from numBlocks
  customCfg.len = (uint16_t)(4 + (numBlocks * 8));
  for (uint8_t i = 0; i < numBlocks; i++)
  {
    uint8_t *block = &customPayload[4 + (i * 8)];
    if ((block[4] & 0x01) && block[0] < 8)
      mask |= (uint8_t)(1 << block[0]);
    if (block[0] == SFE_UBLOX_GNSS_ID_GALILEO) //Record the Galileo block's flags word
      healthGalFlags = (uint32_t)block[4] | ((uint32_t)block[5] << 8) | ((uint32_t)block[6] << 16) | ((uint32_t)block[7] << 24);
  }
  return (mask);
}

//Write the whole constellation configuration with ONE atomic UBX-CFG-GNSS
//(0x06 0x3E) message: poll the current config, flip only the enable bits of
//the five toggleable constellations, then write the full config back in a
//single transaction (one I2C write, one ACK) instead of five separate
//read-modify-write cycles - each of which could silently lose its ACK.
uint8_t writeGnssConfigAtomic(bool wantGPS, bool wantGAL, bool wantGLO, bool wantBDS, bool wantQZSS, uint8_t maxConcurrent, uint16_t maxWait, bool &changed)
{
  changed = false;
  customCfg.cls = 0x06; //UBX-CFG
  customCfg.id  = 0x3E; //UBX-CFG-GNSS
  customCfg.len = 0;    //len = 0 polls the current config into customPayload
  customCfg.startingSpot = 0;
  if (gpsSensor_ublox.sendCommand(&customCfg, maxWait) != SFE_UBLOX_STATUS_DATA_RECEIVED)
    return (GNSS_CFG_POLL_FAILED); //Could not read the current config

  uint8_t numBlocks = customPayload[3]; //Header: msgVer, numTrkChHw, numTrkChUse, numConfigBlocks - blocks start at offset 4
  //Do not trust customCfg.len after a poll in lib 2.2.x - validate numBlocks instead
  if (numBlocks == 0 || numBlocks > ((MAX_PAYLOAD_SIZE - 4) / 8))
    return (GNSS_CFG_MALFORMED);
  customCfg.len = (uint16_t)(4 + (numBlocks * 8));

  bool seenGPS = false, seenGAL = false, seenGLO = false, seenBDS = false, seenQZSS = false;
  for (uint8_t i = 0; i < numBlocks; i++)
  {
    uint8_t *block = &customPayload[4 + (i * 8)]; //gnssId, resTrkCh, maxTrkCh, res, flags[4]
    bool enable = false;
    switch (block[0]) //gnssId
    {
      case SFE_UBLOX_GNSS_ID_GPS:     enable = wantGPS; seenGPS = true; break;
      case SFE_UBLOX_GNSS_ID_GALILEO: enable = wantGAL; seenGAL = true; break;
      case SFE_UBLOX_GNSS_ID_GLONASS: enable = wantGLO; seenGLO = true; break;
      case SFE_UBLOX_GNSS_ID_BEIDOU:  enable = wantBDS; seenBDS = true; break;
      case SFE_UBLOX_GNSS_ID_QZSS:    enable = wantQZSS; seenQZSS = true; break;
      default: continue; //Leave SBAS and any other blocks untouched
    }
    uint8_t origFlags = block[4], origMax = block[2], origSig = block[6], origSigHi = block[7];
    if (enable)
    {
      block[4] |= 0x01;  //flags bit 0 = enable
      //sigCfgMask occupies flags bits 16-31 (block[6], block[7]). A factory-
      //disabled block may have it zeroed - enabling it without a signal
      //selected leaves the module with nothing to track and no GSV output.
      //Enabled blocks on this firmware carry 0x0101 there (e.g. GAL flags
      //0x01010001), so restore that pattern when it is zero.
      if (block[6] == 0) block[6] = 0x01;
      if (block[7] == 0) block[7] = 0x01;
      //M8 Interface Description: maxTrkCh must be >= 4 for every enabled
      //major GNSS, otherwise the module NACKs the whole CFG-GNSS write.
      if (block[2] < 4) block[2] = 8;
    }
    else
      block[4] &= 0xFE;
    if (block[4] != origFlags || block[2] != origMax || block[6] != origSig || block[7] != origSigHi)
      changed = true;
  }
  if (!seenGPS || !seenGAL || !seenGLO || !seenBDS || !seenQZSS)
    return (GNSS_CFG_MISSING_BLOCKS);

  //Every enabled CFG-GNSS block counts toward the module's concurrent-GNSS
  //limit (reported by UBX-MON-GNSS; 3 on the M8Q) - including SBAS, which the
  //factory config has enabled. A write enabling more than the limit is NACKed
  //and the old config stays, which is how Galileo silently never got enabled.
  //Count all enabled blocks and drop SBAS (augmentation only) if over.
  uint8_t enabledCount = 0;
  int sbasBlock = -1;
  for (uint8_t i = 0; i < numBlocks; i++)
  {
    uint8_t *block = &customPayload[4 + (i * 8)];
    if (block[4] & 0x01)
    {
      enabledCount++;
      if (block[0] == SFE_UBLOX_GNSS_ID_SBAS) sbasBlock = i;
    }
  }
  if (enabledCount > maxConcurrent && sbasBlock >= 0)
  {
    customPayload[4 + (sbasBlock * 8) + 4] &= 0xFE; //Clear SBAS enable bit
    enabledCount--;
    changed = true;
    if (settings.printMajorDebugMessages == true)
      Serial.println(F("writeGnssConfigAtomic: SBAS disabled to stay within the concurrent-GNSS limit"));
  }
  if (enabledCount > maxConcurrent)
    return (GNSS_CFG_OVER_LIMIT); //Still over the limit - do not send a config the module will NACK

  customCfg.len = 4 + (numBlocks * 8); //Write the modified config back in one message
  customCfg.startingSpot = 0;
  //In lib 2.2.x a CFG write that is ACKed returns SFE_UBLOX_STATUS_DATA_SENT
  //(ACK-ACK received, no data payload); a NACK returns SFE_UBLOX_STATUS_COMMAND_NACK
  sfe_ublox_status_e writeResult = gpsSensor_ublox.sendCommand(&customCfg, maxWait);
  if (writeResult == SFE_UBLOX_STATUS_DATA_SENT || writeResult == SFE_UBLOX_STATUS_SUCCESS)
    return (GNSS_CFG_ACKED);
  return (GNSS_CFG_WRITE_FAILED);
}

//Set the NMEA protocol version to 4.10 (0x4A) so Galileo is reported in NMEA
//(per the M8 spec / SparkFun lib thread, GAL in GAGSA/GAGSV needs 4.10; the
//2.2.x library cannot set CFG-NMEA, so do it with a raw poll-modify-write).
//The write is persisted by the saveConfiguration() later in beginSensors.
void setNmeaVersion410(uint16_t maxWait)
{
  customCfg.cls = 0x06; //UBX-CFG
  customCfg.id  = UBX_CFG_NMEA; //0x17
  customCfg.len = 0;    //poll
  customCfg.startingSpot = 0;
  if (gpsSensor_ublox.sendCommand(&customCfg, maxWait) != SFE_UBLOX_STATUS_DATA_RECEIVED)
    return;
  if (customCfg.len < 4 || customCfg.len > 64) //sanity-check the received length
    return;
  healthNmeaVer = customPayload[1]; //nmeaVersion byte
  if (customPayload[1] >= 0x4A)    //already 4.10 or newer
    return;
  customPayload[1] = 0x4A;          //NMEA 4.10
  if (gpsSensor_ublox.sendCommand(&customCfg, maxWait) == SFE_UBLOX_STATUS_DATA_SENT) //ACKed write
  {
    healthNmeaVer = 0x4A;
    if (settings.printMajorDebugMessages == true)
      Serial.println(F("setNmeaVersion410: NMEA version set to 4.10"));
  }
}

boolean enableConstellations(uint16_t maxWait)
{
  boolean success = true;

  //The max number of concurrent constellations is a property of the module -
  //read it from UBX-MON-GNSS (3 on SAM-M8Q, 4 on M9/M10) instead of hardcoding.
  //A CFG-GNSS update enabling more than that is rejected by the module - so
  //cap the requested enables here, in priority order GPS > Galileo > GLONASS
  //> BeiDou > QZSS.
  uint8_t maxConcurrent = readMaxConcurrentGnss(maxWait);
  if (maxConcurrent < 1 || maxConcurrent > 8)
    maxConcurrent = 3; //safe default (M8) if the poll failed
  bool wantGPS = settings.sensor_uBlox.enableGPS;
  bool wantGAL = settings.sensor_uBlox.enableGAL;
  bool wantGLO = settings.sensor_uBlox.enableGLO;
  bool wantBDS = settings.sensor_uBlox.enableBDS;
  bool wantQZSS = settings.sensor_uBlox.enableQZSS;
  while ((wantGPS + wantGAL + wantGLO + wantBDS + wantQZSS) > maxConcurrent)
  {
    if (wantQZSS) wantQZSS = false;
    else if (wantBDS) wantBDS = false;
    else if (wantGLO) wantGLO = false;
    else break;
    if (settings.printMajorDebugMessages == true)
      Serial.printf("enableConstellations: module tracks max %d constellations - dropping one (QZSS, then BDS, then GLO)\r\n", maxConcurrent);
  }

  //Apply the whole config in one atomic CFG-GNSS write. Retry once, then fall
  //back to per-constellation read-modify-write enables.
  bool cfgChanged = false;
  uint8_t cfgResult = writeGnssConfigAtomic(wantGPS, wantGAL, wantGLO, wantBDS, wantQZSS, maxConcurrent, maxWait, cfgChanged);
  if (cfgResult != GNSS_CFG_ACKED)
  {
    if (settings.printMajorDebugMessages == true)
      Serial.printf("enableConstellations: atomic CFG-GNSS write failed (code %d), retrying once\r\n", cfgResult);
    cfgResult = writeGnssConfigAtomic(wantGPS, wantGAL, wantGLO, wantBDS, wantQZSS, maxConcurrent, maxWait, cfgChanged);
  }
  success = (cfgResult == GNSS_CFG_ACKED);
  if (success == false)
  {
    if (settings.printMajorDebugMessages == true)
      Serial.println(F("enableConstellations: falling back to per-constellation enables"));
    success = true;
    //SBAS counts toward the M8Q's 3-constellation limit - disable it first or
    //the per-constellation CFG-GNSS writes will be NACKed
    gpsSensor_ublox.enableGNSS(false, SFE_UBLOX_GNSS_ID_SBAS, maxWait);
    success &= gpsSensor_ublox.enableGNSS(wantGPS, SFE_UBLOX_GNSS_ID_GPS, maxWait);
    success &= gpsSensor_ublox.enableGNSS(wantGLO, SFE_UBLOX_GNSS_ID_GLONASS, maxWait);
    success &= gpsSensor_ublox.enableGNSS(wantGAL, SFE_UBLOX_GNSS_ID_GALILEO, maxWait);
    success &= gpsSensor_ublox.enableGNSS(wantBDS, SFE_UBLOX_GNSS_ID_BEIDOU, maxWait);
    success &= gpsSensor_ublox.enableGNSS(wantQZSS, SFE_UBLOX_GNSS_ID_QZSS, maxWait);
  }

  //If the atomic write did not get through, run one final atomic pass after
  //the fallback enables: enableGNSS only flips the enable bit, but a factory-
  //disabled block may have sigCfgMask zeroed - without a signal selected the
  //module reports the constellation enabled yet tracks nothing (no GAGSV).
  if (cfgResult != GNSS_CFG_ACKED)
    cfgResult = writeGnssConfigAtomic(wantGPS, wantGAL, wantGLO, wantBDS, wantQZSS, maxConcurrent, maxWait, cfgChanged);

  //Read back what the module actually reports enabled (single poll) and record
  //it; retry the atomic write once if anything we wanted is missing.
  uint8_t wantedMask = (wantGPS ? (1 << SFE_UBLOX_GNSS_ID_GPS) : 0)
                     | (wantGAL ? (1 << SFE_UBLOX_GNSS_ID_GALILEO) : 0)
                     | (wantGLO ? (1 << SFE_UBLOX_GNSS_ID_GLONASS) : 0)
                     | (wantBDS ? (1 << SFE_UBLOX_GNSS_ID_BEIDOU) : 0)
                     | (wantQZSS ? (1 << SFE_UBLOX_GNSS_ID_QZSS) : 0);
  healthGnssEnabledMask = pollGnssEnabledMask(maxWait);
  if ((healthGnssEnabledMask & wantedMask) != wantedMask)
  {
    if (settings.printMajorDebugMessages == true)
      Serial.printf("enableConstellations: mask 0x%02X missing wanted 0x%02X - retrying atomic write\r\n",
                    healthGnssEnabledMask, wantedMask);
    cfgResult = writeGnssConfigAtomic(wantGPS, wantGAL, wantGLO, wantBDS, wantQZSS, maxConcurrent, maxWait, cfgChanged);
    healthGnssEnabledMask = pollGnssEnabledMask(maxWait);
  }
  healthGnssCfgResult = cfgResult;
  success = ((healthGnssEnabledMask & wantedMask) == wantedMask);

  bool enGPS  = healthGnssEnabledMask & (1 << SFE_UBLOX_GNSS_ID_GPS);
  bool enSBAS = healthGnssEnabledMask & (1 << SFE_UBLOX_GNSS_ID_SBAS);
  bool enGAL  = healthGnssEnabledMask & (1 << SFE_UBLOX_GNSS_ID_GALILEO);
  bool enBDS  = healthGnssEnabledMask & (1 << SFE_UBLOX_GNSS_ID_BEIDOU);
  bool enQZSS = healthGnssEnabledMask & (1 << SFE_UBLOX_GNSS_ID_QZSS);
  bool enGLO  = healthGnssEnabledMask & (1 << SFE_UBLOX_GNSS_ID_GLONASS);

  if (settings.printMinorDebugMessages)
  {
    Serial.printf("enableConstellations: GPS=%d GLO=%d GAL=%d BDS=%d QZSS=%d SBAS=%d (mask 0x%02X, max=%d)\r\n",
      enGPS, enGLO, enGAL, enBDS, enQZSS, enSBAS, healthGnssEnabledMask, maxConcurrent);
    if (success)
    {
      Serial.println(F("enableConstellations: successful"));
    }
    else
    {
      Serial.println(F("enableConstellations: failed!"));
    }
  }

  //M8 Interface Description: if Galileo is enabled, UBX-CFG-GNSS must be
  //followed by UBX-CFG-CFG (save to BBR/flash) and then UBX-CFG-RST with a
  //hardware reset - otherwise Galileo never starts tracking even though the
  //enable bit reads back as set (observed in the field: mask 0x45, ACK ok,
  //but no GAGSV). Do this on EVERY boot when GAL is enabled: the config is
  //persisted to flash, so after the reset the module comes up with GAL active.
  //Do NOT gate on cfgChanged - an earlier run may already have set the bit.
  if (wantGAL && (healthGnssEnabledMask & (1 << SFE_UBLOX_GNSS_ID_GALILEO)))
  {
    gpsSensor_ublox.saveConfiguration(); //UBX-CFG-CFG: save all sections incl. GNSS
    delay(100);
    customCfg.cls = 0x06; //UBX-CFG
    customCfg.id  = 0x04; //UBX-CFG-RST
    customCfg.len = 2;
    customPayload[0] = 0x00; //resetMode 0x00 = hardware reset, immediate
    customPayload[1] = 0x00; //reserved
    customCfg.startingSpot = 0;
    gpsSensor_ublox.sendCommand(&customCfg, 0); //CFG-RST is not ACKed; maxWait 0 = don't wait
    delay(3000); //let the module reboot and reload the saved config
    healthGnssMaskPostReset = pollGnssEnabledMask(maxWait); //ground truth after the reboot
    healthGalFlagsPostReset = healthGalFlags; //pollGnssEnabledMask updated it
    if (settings.printMajorDebugMessages == true)
      Serial.printf("enableConstellations: GAL config changed - saved, hardware-reset GNSS, post-reset mask 0x%02X\r\n",
                    healthGnssMaskPostReset);
  }
  else
  {
    healthGnssMaskPostReset = 0xFF; //no reset performed
    healthGalFlagsPostReset = healthGalFlags;
  }
  return (success);
}

boolean powerManagementTask(uint32_t duration, uint16_t maxWait) //Put the module to sleep for duration ms
{
  // UBX_RXM_PMREQ does not ACK so we expect the return value to be false
  return (gpsSensor_ublox.powerOff(duration, maxWait));
}

//If certain devices are attached, we need to reduce the I2C max speed
void determineMaxI2CSpeed()
{
  uint32_t maxSpeed = 400000; //Assume 400kHz - but beware! 400kHz with no pullups can cause issues.

  //If user wants to limit the I2C bus speed, do it here
  if (maxSpeed > settings.qwiicBusMaxSpeed)
    maxSpeed = settings.qwiicBusMaxSpeed;

  qwiic.setClock(maxSpeed);
}

//Read the VIN voltage
float readVIN()
{
  // Only supported on >= V10 hardware
#if(HARDWARE_VERSION_MAJOR == 0)
  return(0.0); // Return 0.0V on old hardware
#else
  int div3 = analogRead(PIN_VIN_MONITOR); //Read VIN across a 1/3 resistor divider
  float vin = (float)div3 * 3.0 * 2.0 / 16384.0; //Convert 1/3 VIN to VIN (14-bit resolution)
  vin = vin * settings.vinCorrectionFactor; //Correct for divider impedance (determined experimentally)
  return (vin);
#endif
}
