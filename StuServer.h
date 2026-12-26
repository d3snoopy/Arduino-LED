
#ifndef StuServer_h
#define StuServer_h

#include "LEDControl.h"
#include "Arduino.h"
#include "WiFi.h"
#include "FS.h"
#include <LittleFS.h>

class StuServer
{
  public:
    StuServer();
    void begin();
    bool pickPage(String pageText);
    bool displayPage(WiFiClient client, String POSTResult = "");
    String parsePOST(String line);
    bool connectWiFi(bool interactive=false);
    LEDControl _LED;

  private:
    int _pageRequested;
    String _GETParam;
    String _ssid;
    String _password;
    String _webPass;
    bool _wifiHasConnected;
    uint8_t _wifiConnectAttempts;
    bool _wifiReconnect;
    bool _wifiRevert;
    bool _wifiSave;
    void htmlHeader(WiFiClient client, String title, String POSTResult = "");
    void htmlFooter(WiFiClient client);
    bool checkPassword(String &line);
    String findVal(String &line, String key);
    void adminPage(WiFiClient client, String POSTResult = "");
    void configPage(WiFiClient client, String POSTResult = "");
    void setupPage(WiFiClient client, String POSTResult = "");
    void LUTPage(WiFiClient client, String POSTResult = "");
    void indexPage(WiFiClient client);
    void styleCSS(WiFiClient client);
    void favICON(WiFiClient client);
    String parseAdmin(String &line);
    String parseConfig(String &line);
    String parseSetup(String &line);
    String parseLUT(String &line);
    void getWiFi();
    String cfgHtmlSelect(WiFiClient client, uint8_t n, const char* Labels[], const char* IDs[], uint8_t numItems, File &file);
    void cfgLUTSelect(WiFiClient client, uint8_t n, uint8_t numItems, File &file);
    void getAdmin(fs::FS &fs);
    void putAdmin(fs::FS &fs);
    String getLine(File &file, bool convk);
    void putLine(File &file, String line);
    int32_t getxkFloat(File &file);
    void putxkFloat(File &file, String value);
    void putAddrStr(File &file, String s);
    String getAddrString(File &file);
};

#endif
