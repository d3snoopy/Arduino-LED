#include <Arduino.h>
#include <WiFi.h>
#include <StuServer.h>
#include <Wire.h>
#include <OneWire.h>
#include <DallasTemperature.h>


#define lightSDA 21
#define lightSCL 22
//The light sensor is at address 0x29.
#define OWPin 32


//TODO: Addin MiniLED support to allow aRGB control.


// Define some constants.
StuServer LEDServer;
WiFiServer server(80);
WiFiUDP ddp;
uint8_t ddpSeq = 0;


bool doReconnect = false;
uint32_t reconnectTime = 0;
uint16_t outUpdateTime = 100; //milliseconds.
uint32_t nextOut = 0;
uint16_t inUpdateTime = 1000; //milliseconds.
uint32_t nextIn = 1000;
uint32_t nextLight = 0;
uint32_t lastmillis = 0;
bool lightRunning = false;
uint32_t nextTempScan = 0;
uint32_t tempScanTime = 86400000; //24 hours in milliseconds.

//The DallasTemperature stuff.
OneWire oneWire(OWPin);
DallasTemperature sensors(&oneWire);

void setup() {
  // put your setup code here, to run once:
  Serial.begin(115200);
  Serial.println();
  Serial.println("Starting Up");

  // start the light sensor. Do this before starting the server because the server sets the sensitivity.
  Serial.println("Starting light sensor");
  Wire.begin(lightSDA, lightSCL);  //TODO: when we add in a temperature bus, may need to do TwoWire.
  Serial.println("Loaded light sensor");

  // initate the StuServer. This will connect to the WiFi.
  Serial.println("Starting LEDServer");
  LEDServer.begin();
  Serial.println("Loaded LEDServer");

  // start the temperature sensors.
  Serial.println("Starting temperature sensors");
  sensors.begin();
  Serial.println("Loaded temperature sensors");

  // start our web server
  server.begin();
  ddp.begin(4048);

  // Print out the contents of LUT1 because it's being weird.

  //LittleFS.remove("/LUT1.txt");
  /*
  File file = LittleFS.open("/LUT1.txt");
  while (file.available()) {
    uint8_t c = file.read();
    Serial.println(c);
  }
  file.close();
  */
}

void loop() {

  if (millis() < lastmillis) {
    //Handle millis rollover.
    nextOut = 0;
    nextIn = 1000;
    nextLight = 0;
  }

  doDDP();

  doLight();

  //Check for requests on the webserver.
  bool reConnectFlag = doWebserver();
  if (reConnectFlag) {
    //We've been flagged to reconnect.
    doReconnect = true;
    reconnectTime = millis() + 1000; //Try to reconnect after one second. This gives time for the other pages to load.
  }

  //Reconnect if flagged and it's time.
  //Note: in this design, if we try a bad new reconnect, and then on revert it still fails, it'll rack up the counter and end up with the wifi info wiped.
  if (millis() > reconnectTime && doReconnect) {
    bool recRes = LEDServer.connectWiFi();
    if (recRes) {
      doReconnect = false;
    } else {
      reconnectTime = millis() + 1000;
    }
  }

  //Read the inputs and do LUT calculations.
  if (nextIn < millis()) {
    doTemp();
    LEDServer._LED.calcLUT();
    nextIn = millis()+inUpdateTime;
    if (!lightRunning) nextLight = nextIn - 300; //This overrides the number the the light read sets, but tries to get the light value just in time for when it's used. But, don't touch it if the light is actually running.
  }

  //Set the output.
  if (nextOut < millis()) {
    LEDServer._LED.setLED();
    nextOut = millis()+outUpdateTime;
  }
  
  lastmillis = millis();
}

bool doWebserver() {
  WiFiClient client = server.available();

  if (client) {
    Serial.println("new client");

    bool currentLineIsBlank = true;
    bool holdForPOST = false;
    bool parsingPOST = false;
    unsigned int POSTCounter = 0;
    unsigned int POSTLength = 0;
    String thisLine = "";
    String POSTResult = "";

    while (client.connected()) {
      if (client.available()) {
        char c = client.read();
        Serial.write(c);
        thisLine += c;

        if (c == '\n' && currentLineIsBlank) {
          // We are at the end of the request, or moving into the POST data.
          if (holdForPOST)
          {
            parsingPOST = true;
            continue;
          } else {
            // We are at the end of a GET request.
            break;
          }
        }

        if (parsingPOST) {
          // We are parsing the final line of the request, which is the POST parameters.
          // This line does not have a trailing \n, so we have to run a counter to know when
          // to parse the line and break out of the loop.
          POSTCounter ++;
          if (POSTCounter == POSTLength) {
            //We have all of our POST content.
            //POSTResult = LEDServer.parsePOST(thisLine, POSTLength);
            POSTResult = LEDServer.parsePOST(thisLine);
            break;
          }
        }
        if (c == '\n') {
          //We found the end of a line, reset flag for next line.
          currentLineIsBlank = true;
          // Test for this being the line that defines what's requested.
          bool foundPOST = LEDServer.pickPage(thisLine);
          if (foundPOST) holdForPOST = true;

          // If we're holding for POST, we need to catch the content-length line and record the length.
          if (holdForPOST && thisLine.indexOf("Content-Length") >= 0) {
            POSTLength = thisLine.substring(16).toInt();
          }
          thisLine = "";
        } else if (c != '\r') {
          currentLineIsBlank = false;
        }
      }
    }

    // display the page.
    return LEDServer.displayPage(client, POSTResult);
  } else {
    return false;
  }
}

void doDDP() {
  uint8_t packetSize = ddp.parsePacket();
  if (packetSize) {
    // receive incoming UDP packet.
    //Serial.println("Received a DDP Packet");
    uint16_t byteCtr = 0;
    uint16_t valCtr = 0;
    while(ddp.available()) {
      uint8_t c = ddp.read();
      switch (byteCtr) {
        case 0:
        case 2:
        case 3:
        case 4:
        case 5:
        case 6:
        case 7:
        case 8:
        case 9:
          //ignore the byte.
          break;
        case 1:
          //this is the sequence number. If it matches the last one we saw, flush the buffer and return.
          if (c == ddpSeq) {
            ddp.flush();
            return;
          } else {
            //This is a new sequence number. Remember it and keep parsing.
            ddpSeq = c;
            Serial.println("New DDP Values");
          }
          break;
        default:
          //We are parsing the data.
          LEDServer._LED.setDDPVal(valCtr, c);
          valCtr++;
      }
      byteCtr++;
    }
  }

  //Received 40 bytes from 192.168.1.166, port 49534
  //UDP packet contents:4105010100000000001EFF00FFFF00FFFF00FFFF00FFFF00FFFF00FFFF00FFFF00FFFF00FFFF00FF - this is for 10LEDs from OpenRGB.
  //0100 0001 1010 0001 0001 0000 0000 0000 0000 0001 1110
  //push flag is true. Do I need to parse? do I ever have multi packet?
  //0: 41 just ignore it.
  //1: 05 is the sequence number. 1-15. Keep a log b/c repeats of the same seq num can be ignored.
  //2: 01 data type: just ignore (it's undefined)
  //3: 01 default output device. just ignore.
  //4-7: 00000000 data offset (0) - don't know if I ever need to parse?
  //8-9: 001E data length in bytes - I'm not sure if I need to care about this??
  //10 and on: 3 bytes per LED, for R, G, B (uint8t)


}

void doLight() {
  //If flagged for a gain update and we're not in the middle of a read, update the gain.
  if (LEDServer._LED._updateLightGain && !lightRunning) {
    //Set the gain configuration of the light sensor.
    //Wire.beginTransmission(0x29);
    //Wire.write(0xA0);
    //Wire.write(0x03);
    //Wire.endTransmission();
    //TODO: Move this over to a flaggeed operation that the doLight does.
    Wire.beginTransmission(0x29);
    Wire.write(0xA1);
    Wire.write(0x80); //System Reset
    Wire.endTransmission();
    Wire.beginTransmission(0x29);
    Wire.write(0xA1);
    switch (LEDServer._LED._lightGain) {
      case 0:
        Wire.write(0x01); //Low Gain, 200ms
        break;
      case 1:
        Wire.write(0x11); //Medium Gain, 200ms
        break;
      case 2:
        Wire.write(0x21); //High Gain, 200ms
        break;
      case 3:
        Wire.write(0x31); //Maximum Gain, 200ms
        break;
    }
    Wire.endTransmission();
    Wire.beginTransmission(0x29);
    Wire.write(0xA0);
    Wire.write(0x00);  //Disable the chip (not sure it's strictly required, but doing it anyway.)
    Wire.endTransmission();

    LEDServer._LED._updateLightGain = false;
  }

  //If we're past next light and a light isn't running, then kick one off.
  if (millis() > nextLight && !lightRunning) {
    //Serial.println("Starting a light read"); ///////////
    Wire.beginTransmission(0x29);
    Wire.write(0xA0);
    Wire.write(0x03);
    uint8_t thisRes = Wire.endTransmission();
    //This started a light sensor read.
    if (!thisRes) {
      lightRunning = true;
    } else {
      //The read failed. Maybe we don't have a light sensor attached?
      //Just delay the until the next scheduled time.
      nextLight = millis()+inUpdateTime;
    }
  }

  //If light is running see if it's ready and save it.
  if (lightRunning) {
    Wire.beginTransmission(0x29);
    Wire.write(0xA0 | 0x13);
    Wire.endTransmission(false);
    Wire.requestFrom(0x29, 1);
    uint8_t haveRes = Wire.read();
    if (haveRes == 49) {
      //Serial.println("Light result ready"); //////////////////////
      //We do have a result ready.
      uint8_t ch[4] = {};
      uint8_t reg[4] = {0x14, 0x15, 0x16, 0x17};
      for (uint8_t i=0; i<4; i++) {
        Wire.beginTransmission(0x29);
        Wire.write(0xA0 | reg[i]);
        Wire.endTransmission(false);
        Wire.requestFrom(0x29, 1);
        ch[i] = Wire.read();
      }

      //Disable the chip
      Wire.beginTransmission(0x29);
      Wire.write(0xA0);
      Wire.write(0x00);
      Wire.endTransmission();

      //Set our next read time and reset the running flag.
      nextLight = millis()+inUpdateTime; //Sorta async with nextIn, but any way that keys on nextIn runs the risk of running too often/too few.
      lightRunning = false;
      //Serial.println("Finished a light read");
      //Serial.printf("Values: %u %u %u %u\n", ch[0], ch[1], ch[2], ch[3]);

      //Save the read values to our LED Control object.
      LEDServer._LED.setLight(ch);
    }
  }
}

void doTemp() {
  //If we're past our next scan, do a scan of the sensor IDs on the bus and update our LUT alignment.
  if (millis() > nextTempScan) {
    //Find out what sensors we have and populate them in the list.
    Serial.println("Getting number of sensors");

    //Manually count the devices based on whether we get a good address.
    sensors.requestTemperatures();

    uint8_t numSensors = 0;
    while (numSensors < LEDServer._LED._maxTemp) {
      DeviceAddress thisAddress;
      if (sensors.getAddress(thisAddress, numSensors)) {
        LEDServer._LED.setAddress(numSensors, thisAddress);
        numSensors++;
      } else {
        //Out of addresses.
        LEDServer._LED._numTemp = numSensors;
        break;
      }
    }
    //Make sure to schedule the next scan after doing it.
    nextTempScan = millis() + tempScanTime;

    //Also, need to re-read the LUTs so the ID alignment is reset (if needed).
    LEDServer._LED.getLUT(LittleFS);
  }

  //Function only called every nextIn, so don't need to check the time or update the next scheduled time.
  for (uint8_t i=0;i<LEDServer._LED._numTemp;i++) {
    DeviceAddress a;
    LEDServer._LED.getTempAddress(i, a);
    if (LEDServer._LED._tempUnits == 0) {
      LEDServer._LED.setTemp(i, sensors.getTempC(a));
    } else {
      LEDServer._LED.setTemp(i, sensors.getTempF(a));
    }
  }
}