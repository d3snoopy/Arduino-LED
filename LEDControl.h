
#ifndef LEDControl_h
#define LEDControl_h

#include "Arduino.h"
#include "FS.h"
#include "WiFi.h"
#include <LittleFS.h>
#include <DallasTemperature.h>

class LEDControl
{
  public:
    LEDControl();
    void begin();
    void setLED();
    void calcLUT();
    void setDDPVal(uint16_t idx, uint8_t val);
    void setLight(uint8_t c[]);
    void printStatus(WiFiClient client);
    void getLUT(fs::FS &fs);
    uint8_t _outCfg;
    uint8_t _tempPin;
    uint8_t _5947DIN;
    uint8_t _5947CLK;
    uint8_t _5947LAT;
    uint8_t _5947NUM;
    uint8_t _59711DI;
    uint8_t _59711CI;
    uint8_t _59711NUM;
    uint8_t _nChain;
    uint8_t _nLUT;
    uint16_t _nChan;
    uint8_t _maxManLinks;
    uint8_t _maxAutoLinks;
    uint8_t _maxTLC5947;
    uint8_t _maxTLC59711;
    uint8_t _maxChain;
    uint8_t _maxLUT;
    uint8_t _maxLUTEntries;
    uint16_t _maxChan;
    uint8_t _SSz;
    uint8_t _lightGain;
    uint16_t _lightVals[2];
    uint8_t _maxTemp;
    uint8_t _tempUnits;
    void setTemp(uint8_t i, float t);
    void setAddress(uint8_t i, DeviceAddress a);
    void getTempAddress(uint8_t i, DeviceAddress &a);
    String address2String(DeviceAddress a);
    String tempIdx2String(uint8_t idx);
    uint8_t _numTemp;
    bool _updateLightGain;

  private:
    int _pageRequested;
    void getConfig(fs::FS &fs);
    void getSetup(fs::FS &fs);
    int32_t calcTriangle(int32_t P1, int32_t P2, int32_t P3, uint32_t time);
    int32_t calcSquare(int32_t P1, int32_t P2, int32_t P3, uint32_t time);
    int32_t calcQuad(int32_t P1, int32_t P2, int32_t P3, uint32_t time);
    int32_t calcCos(int32_t P1, int32_t P2, int32_t P3, uint32_t time);
    int32_t getFunct(uint32_t time, uint8_t c, uint8_t s);
    float getTemp(uint8_t id);
};

#endif
