#include "Arduino.h"
#include "StuServer.h"
#include "LEDControl.h"
#include "WiFi.h"
#include "favicon.svg.h"
#include "FS.h"
#include <LittleFS.h>
#include <DallasTemperature.h>

// printf: u - unsigned int
// d or i: signed int
// f: float
// s: string

#define FORMAT_LITTLEFS_IF_FAILED true

static const uint8_t maxWiFiAttempts = 60;
static const uint8_t maxWiFiBootFails = 10;
static const uint32_t maxNum = 1000000;

//Some standard strings.
const char br[] = "<br>";

//Values for the bool packing.
uint8_t packVals[] = {128, 64, 32, 16, 8, 4, 2, 1};

// *************Setup********************
//Setup constants for the Setup Page
static const unsigned int setupNumEntries = 6;
static const char* setupLabels[] = {
  "Light Sensor gain mode",
  "Tempterature Sensor units",
  "Number of TLC5947 in the chain:",
  "Number of TLC59711 in the chain:",
  "Number of Output Chains to configure:",
  "Number of Input Look Up Tables to configure:"
};
static const char* setupIDs[] = {
  "LG",
  "TU",
  "5947NUM",
  "59711NUM",
  "nChain",
  "nLUT"
};

static const uint8_t numLightModes = 4;
static const char* lightModes[] = {
  "Low gain",
  "Medium gain",
  "High gain",
  "Maximum gain"
};

static const uint8_t numTempUnits = 2;
static const char* tempUnits[] = {
  "Celsius",
  "Fahrenheit"
};

// *************Configure********************
static const uint8_t inputNumEntries = 2;
static const char* inputLabels[] = {
  "Constant",
  "Input Lookup Table"};
static const char* inputIDs[] = {
  "c",
  "l"};

static const uint8_t functionNumEntries = 5;
static const char* functionLabels[] = {
  "Constant",
  "Triangle",
  "Square",
  "Quadratic",
  "Gaussian"};
static const char* functionIDs[] = {
  "c",
  "t",
  "s",
  "q",
  "g"};

static const uint8_t fnNumParam = 3;
static const char* functionPNames[][30] = { //First dim: Function Selection, second dim: Parameter number.
  {"",
  "Duration source",
  "Duration source",
  "Duration source",
  "Width source"
  },{
  "",
  "Period source",
  "Period source",
  "Period source",
  "Period source"
  },{
  "",
  "Peak % duration source",
  "", //Was duty cycle percent, but duty cycle is implied based on duration and period.
  "",
  "Shape factor"
  }};

static const char* functionTimeLblIDs[] = {
  "DTP1",
  "DTP2",
  "DTP3"
};

static const char* fnParamDivIDs[] = {
  "DivP1",
  "DivP2",
  "DivP3"
};

static const unsigned int functionParamNumEntries = 2; //Note changing the number of these has impacts on the number of HTML elements created and code below - change with caution.
static const char* functionParamLabels[] = {
  "Constant",
  "Input look up table"};
static const char* functionParamIDs[] = {
  "c",
  "l"};

// Trying an approach of holding all of the IDs up here to see if it makes parsing/saving/processing easier.
static const uint8_t numConfigIDElem = 22;
static const char* configIDs[] = { //Also map of how data will be stored in /config.txt. Each item separated by a newline \n.
  "SV", //0 1+1 Source for values (value will be one of the inputIDs above) (char)
  "VC", //1 4+1 Constant for Values (x1k long)
  "VL", //2 1+1 Input LUT selection for Values. (uint8_t)
  "I-", //3 24+1 Input offsets and multipliers. RO RM GO GM BO BM (6 1xk)
  "TF", //4 1+1 Time variation function (value will also be one of the inputIDs above) (char)
  "FTP1", //5 1+1 Function for times - Source of parameter one. (char)
  "FTP1C", //6 4+1 Constant for parameter1 if constant selected. (x1k long)
  "FTP1L", //7 1+1 Input LUT for parameter1 if LUT selected. (uint8_t)
  "FTP2", //8 1+1 Function for times - Source of parameter two. (char)
  "FTP2C", //9 4+1 Constant for parameter2 if constant selected. (x1k long)
  "FTP2L", //10 1+1 Input LUT for parameter2 if LUT selected. (uint8_t)
  "FTP3", //11 1+1 Function for values - Source of parameter two. (char)
  "FTP3C", //12 4+1 Constant for parameter2 if constant selected. (x1k long)
  "FTP3L", //13 1+1 Input for parameter2 if LUT selected. (uint8_t)
  "D-",  //14 12+1 Delay values for R, G, B. (3 x1k long)
  "N",   //15 1+1 Number of chain elements. (uint8_t)
  "A",   //16 1+1 Radio button for manual/automatic increments for chain elements. Handling a bit specially. For a test: is M-A is present (set to A) then it's automatic, is M-M is present (set to M) then it's manual. (Saved as either A or M)
  "AS", //17 1+1 Increment selection. (char)
  "AC", //18 4+1 Constant delay increment. (x1k long)
  "AL", //19 1+1 Input LUT selection for delay increments. (uint8_t)
  "C-", //20 nChan/8+1 per line. nLink lines. Chain Selection data. Double list. Fully formed it's: C-[linkNumber]-[setNumber]. Note: we key on this being entry #31 in parsing and handle specially, so be careful about changing this guy's position. (bool) Saved as packed uint8_t. One line per chain link.
  "M-" //21 36+1 per line. nLink lines. Manual offset/multiplier/delay data. All offsets/mult/delays are relative to the input (not incremental) RO RM RD GO GM GD BO BM BD (9 x1k long per line)
};

//Tightly coupled to the list above and the Configure page generation below.
static const char* configNames[] = {
  "Source input values", //0
  "Constant value", //1
  "Input look up table", //2
  "", //3
  "Input time variation function", //4
  "", //5
  "", //6
  "", //7
  "", //8
  "", //9
  "", //10
  "", //11
  "", //12
  "", //13
  "", //14
  "Number of chain elements", //15
  "Chain Configuration", //16
  "Incremental link delay", //17
  "", //18
  "", //19
  "", //20
  "" //21
};

static const char* MONames[] = {
  "Offset",
  "Multiplier"
};

static const char* MOIDs[] = {
  "O",
  "M"
};

// *************Admin********************
static const uint8_t adminNumEntries = 4;
static const char* adminLabels[] = {
  "New WIFI SSID:",
  "New WIFI Password:",
  "New web interface password:",
  "Repeat new web interface password:"};
static const char* adminIDs[] = {
  "newSSID",
  "newSSIDPass",
  "newWebPass",
  "rptWebPass"};
const unsigned int adminBreaks[] = {1, 2, 1, 2}; //this is how many BRs trail the entry.

// Admin file structure:
// filename: "/admin.txt"
// 1: _ssid\n
// 2: _password\n
// 3: _wifiHasSucceeded\n
// 4: _wifiConnectAttempts\n
// 5: _webPass\n
// 6:

// *************LUTs**********************
static const uint8_t LUTNumEntries = 6;
static const char* LUTlabels[] = {
  "Input",
  "Temperature Sensor ID",
  "Light Sensor Number",
  "DDP Channel",
  "Number of table entries",
  ""
};
static const char* LUTIDs[] = { //Almost overloaded with the LUTIds above. Be careful!
  "I", //File line 0: String, but always a single character.
  "T", //1: 8 uint8_t for a temp ID.
  "L", //2: uint8_t
  "D", //3: uint8_t
  "N", //4: uint8_t
  "V-" //5+: lines of four 1kFloats, corresponding to table rows.
};

static const uint8_t LUTInputNumEntries = 4;
static const char* LUTInputLabels[] = {
  "---Make a Selection---",
  "Temperature Sensor",
  "Light Sensor",
  "DDP Channel"
};
static const char* LUTInputIDs[] = {
  "0",
  "T",
  "L",
  "D"
};

static const uint8_t numLight = 3;
static const char* lightNames[] = {
  "Visible",
  "Infrared",
  "Full Spectrum"
};

static const char* letters[] = {"R", "G", "B"};
static const uint8_t maxDDPChan = 10;

// *************The Code*******************
StuServer::StuServer()
{
  unsigned int _wifiConnectAttempts = 0;
  String _ssid = "";
  String _password = "";
  String _webPass = "";
  bool _wifiHasConnected = false;
  bool _wifiReconnect = false;
  bool _wifiRevert = false;
  LEDControl _LED();
}

void StuServer::begin()
{
  Serial.println("Starting LittleFS");
  if (!LittleFS.begin(FORMAT_LITTLEFS_IF_FAILED)) {
    Serial.println("LittleFS Mount Failed");
    return;
  }

  Serial.println("Starting Admin");
  getAdmin(LittleFS);
  Serial.println("Starting LED");
  _LED.begin();
  connectWiFi(true);  //On startup, do the interactive startup.
}

bool StuServer::pickPage(String thisLine)
{
  int pageStart = 0;
  int pageEnd = 0;
  bool foundLine = false;
  bool methodPOST = false;
  if(thisLine.indexOf("GET") >= 0) {
    pageStart = thisLine.indexOf("GET") + 4;
    pageEnd = thisLine.indexOf("HTTP") - 1;
    if(thisLine.indexOf("?") >= 0) {
      //We also got some GET parameters.
      uint16_t i = thisLine.indexOf("?");
      _GETParam = thisLine.substring(i+1,pageEnd);
      pageEnd = i;
    } else {
      _GETParam = "";
    }
    Serial.printf("GET method to request the page: %s", thisLine.substring(pageStart, pageEnd));
    if (_GETParam) Serial.printf(" with GET Parameters: %s", _GETParam.c_str());
    Serial.println("");
    methodPOST = false;
    foundLine = true;
  } else if (thisLine.indexOf("POST") >= 0) { // Same for POST.
    pageStart = thisLine.indexOf("POST") + 5;
    pageEnd = thisLine.indexOf("HTTP") - 1;
    if(thisLine.indexOf("?") >= 0) {
      //We also got some GET parameters.
      uint16_t i = thisLine.indexOf("?");
      _GETParam = thisLine.substring(i+1,pageEnd);
      pageEnd = i;
    } else {
      _GETParam = "";
    }
    Serial.printf("POST method to request the page: %s", thisLine.substring(pageStart, pageEnd));
    if (_GETParam) Serial.printf(" with GET Parameters: %s", _GETParam.c_str());
    Serial.println("");
    methodPOST = true;
    foundLine = true;
  }
  if (foundLine) {
    String l = thisLine.substring(pageStart, pageEnd);
    if (l.equals("/style.css")) {
      _pageRequested = 0;
    } else if (l.equals("/favicon.svg")) {
      _pageRequested = 1;
    } else if (l.equals("/configure")) {
      _pageRequested = 3;
    } else if (l.equals("/setup")) {
      _pageRequested = 4;
    } else if (l.equals("/admin")) {
      _pageRequested = 5;
    } else if (l.equals("/LUT")) {
      _pageRequested = 6;  
    } else {
      _pageRequested = 2;
    }
  }
  return methodPOST;
}

bool StuServer::displayPage(WiFiClient client, String POSTResult)
{
  switch (_pageRequested) {
    case 0:
      styleCSS(client);
      break;
    case 1:
      favICON(client);
      break;
    case 5:
      adminPage(client, POSTResult);
      break;
    case 3:
      configPage(client, POSTResult);
      break;
    case 4:
      setupPage(client, POSTResult);
      break;
    case 6:
      LUTPage(client, POSTResult);
      break;
    default:
      indexPage(client);
      break;
  }
  return _wifiReconnect;
}

String StuServer::parsePOST(String line)
{  
  String POSTResult = "";
  switch (_pageRequested) {
    case 5:
      POSTResult = parseAdmin(line);
      break;
    case 3:
      POSTResult = parseConfig(line);
      break;
    case 4:
      POSTResult = parseSetup(line);
      break;
    case 6:
      POSTResult = parseLUT(line);
      break;
    default:
      break;
  }
  return POSTResult;
}

void StuServer::adminPage(WiFiClient client, String POSTResult)
{
  String title = "Admin";
  htmlHeader(client, title, POSTResult);
  client.println("<h1>Admin</h1>");
  client.println("<form method=\"post\" action=\"admin\">");
  client.println("<p>Note: WIFI changes will only save after a successful connection to the new network.</p>");

  for (int i = 0; i < adminNumEntries; i++) {
    client.printf("<label for=\"%s\">%s</label>\n",
      adminIDs[i], adminLabels[i]);
    client.printf("<input type=\"text\" name=\"%s\" id=\"%s\">\n",
      adminIDs[i], adminIDs[i]);
    for (int j = 0; j < adminBreaks[i]; j++) {
      client.println(br);
    }
  }

  client.println("<label for=\"password\">Old Password:</label>");
  client.println("<input type=\"password\" id=\"pass\" name=\"pass\">");
  client.println(br);
  client.println("<input type=\"submit\" value=\"Submit\">");
  client.println("</form>");
  htmlFooter(client);
}

String StuServer::parseAdmin(String &line)
{
  line.trim();

  // Check the password and do nothing if not right.
  if (!checkPassword(line)) {
    String POSTResult = "Wrong Password";
    return POSTResult;
  } 
  String POSTResult = "";
  Serial.println();
  Serial.println();

  //Test for a changed webPass.
  String newPass = findVal(line, adminIDs[2]);

  if (newPass != "") {
    //Non-empty
    if (newPass == findVal(line, adminIDs[3])) {
      //Both values the same.
      _webPass = newPass;
      putAdmin(LittleFS);
      Serial.print("Webpass changed to: ");
      Serial.println(_webPass);
      POSTResult = "Web password changed.";
    } else {
      POSTResult = "Passwords did not match.";
      Serial.println("Password change attempt but did not match.");
      Serial.print("First pass: ");
      Serial.println(newPass);
      Serial.print("Second pass: ");
      Serial.println(findVal(line, adminIDs[3]));
    }
  }

  String newSSID = findVal(line, adminIDs[0]);
  String newSSIDPass = findVal(line, adminIDs[1]);

  if (newSSID != "" && newSSIDPass != "") {
    //We got a new SSID entry and a new password. Test it out.
    Serial.println("Got new WIFI info, testing it out.");
    Serial.print("SSID: ");
    Serial.print(newSSID);
    Serial.print(" password: ");
    Serial.println(newSSIDPass);

    //Display a page saying we trying a new Wifi, wait for a bit then try again.
    POSTResult += "Testing new WiFi - wait around 30 seconds and then try to reconnect on the new WiFi. If test fails, the system will revert to the previous connection.";

    _ssid = newSSID;
    _password = newSSIDPass;
    _wifiReconnect = true;
    _wifiHasConnected = false;
  }
  return POSTResult;
}

void StuServer::configPage(WiFiClient client, String POSTResult)
{
  String title = "Configure";
  htmlHeader(client, title, POSTResult);

  uint8_t outCfg = _LED._outCfg;

  if (outCfg == 2) {
    //Direct DDP. No action to take on this page.
    client.println("<p>Direct Display Protocol mode selected. Lights will be directly set by the DDP controller.</p>");
    htmlFooter(client);
    return;
  }

  String chanLbl = "";
  if (!outCfg) {
    chanLbl = "RGB";
  } else {
    chanLbl = "Ch.";
  }

  String chainNum = "1";
  uint8_t CN = _GETParam.toInt();
  if (CN > 0 && CN <= 10) {
    chainNum = _GETParam;
  } else {
    CN = 1;
  }
  String thisChainFile = "/config"+chainNum+".txt";
  File file = LittleFS.open(thisChainFile); //config + the chain number.
  Serial.printf("Opening file: %s\n", thisChainFile);

  uint8_t n = 0; //Counter for our input IDs.

  client.println("<h1>Configure Output Chains</h1>");
  client.println("<p>Output values scale from 0 to 255.99");
  client.println(br);
  client.println("Each function scales the value multiplier between 0 and full scale.");
  client.println(br);
  client.println("Offsets are applied after all scaling & multipliers.");
  client.println(br);
  client.println("Delays and Function parameter units are seconds unless otherwise specified.</p>");
  client.println(br);
  client.printf("<form method=\"post\" action=\"configure?%s\">\n", _GETParam);
  client.printf("<input type=\"hidden\" id=\"CN\" name=\"CN\" value=\"%u\">\n", CN);
  client.println("<fieldset>");
  client.printf("<legend>Chain #%s</legend>", chainNum);
  client.println("<h3>Input Values</h3>");
  client.printf("<label for=\"%s\">%s</label>\n", configIDs[n], configNames[n]);
  String valSel = cfgHtmlSelect(client, n, inputLabels, inputIDs, inputNumEntries, file);
  n++;

  client.println(br);
  if (valSel == inputIDs[0]) {
    client.println("<div id=\"DVC\">");
  } else {
    client.println("<div id=\"DVC\" style=\"display: none;\">");
  }
  client.printf("<label for=\"%s\">Constant Value:</label>\n", configIDs[n]);

  String constVal = getLine(file, true);

  client.printf("<input type=\"number\" name=\"%s\" id=\"%s\" value=\"%s\" step=\"any\" min=\"-%u\" max=\"%u\">\n", configIDs[n], configIDs[n], constVal, maxNum, maxNum);
  n++;
  client.println("</div>");

  if (valSel == inputIDs[1]) {
    client.println("<div id=\"DVL\">");
  } else {
    client.println("<div id=\"DVL\" style=\"display: none;\">");
  }
  client.printf("<label for=\"%s\">%s</label>\n", configIDs[n], configNames[n]);
  cfgLUTSelect(client, n, _LED._nLUT, file);
  n++;
  client.println("</div>");

  client.println("<h3>Input Modifiers</h3>");
  uint8_t counter = 0;
  for (uint8_t i = 0; i<3; i++) {
    for (uint8_t j = 0; j<2; j++) {
      if (_LED._SSz > 1) {
        client.printf("<label for=\"%s%i\">%s %s:</label>\n", configIDs[n], counter, letters[i], MONames[j]);
      } else {
        if (i == 0) {
          client.printf("<label for=\"%s%i\">%s %s:</label>\n", configIDs[n], counter, "Value", MONames[j]);
        }
      }
      float thisV;
      if (file) {
        int32_t v = getxkFloat(file);
        thisV = (float) v/1000;
      } else {
        if (j == 0) {
          //Offset
          thisV = 0;
        } else {
          thisV = 1;
        }
      }
      if (i<_LED._SSz) {
        client.printf("<input type=\"number\" name=\"%s%i\" id=\"%s%i\" step=\"any\" value=\"%f\" min=\"-%u\" max=\"%u\">\n", configIDs[n], counter, configIDs[n], counter, thisV, maxNum, maxNum);
      } else {
        client.printf("<input type=\"hidden\" name=\"%s%i\" id=\"%s%i\" step=\"any\" value=\"%f\" min=\"-%u\" max=\"%u\">\n", configIDs[n], counter, configIDs[n], counter, thisV, maxNum, maxNum);
      }
      counter++;
    }
    client.println(br);
  }
  if (file) file.read(); //Flush out the final newline.
  n++;

  //Beginning of the time variation function.
  client.println("<hr>"); //Beginning of the times part.
  client.println("<h3>Input variation</h3>");
  client.printf("<label for=\"%s\">%s</label>\n", configIDs[n], configNames[n]);
  String fVal = cfgHtmlSelect(client, n, functionLabels, functionIDs, functionNumEntries, file);

  //Find what value we have previously saved.
  int8_t fNum = -1;
  for (int i = 0; i < functionNumEntries; i++) {
    if (fVal == functionIDs[i]) {
      fNum = i;
      break;
    }
  }
  n++;
  client.println(br);
  bool paramShowLUT[fnNumParam] = {false, false, false};

  for (uint8_t i=0; i<fnNumParam; i++) {

    if (fNum == -1) {
      client.printf("<div id=\"%s\" style=\"display: none;\">\n", fnParamDivIDs[i]);
      client.printf("<label for=\"%s\" id=\"%s\">%s</label>\n", configIDs[n], functionTimeLblIDs[i], configNames[n]);
    } else {
      if (functionPNames[i][fNum] == "") {
        client.printf("<div id=\"%s\" style=\"display: none;\">\n", fnParamDivIDs[i]);
      } else {
        client.printf("<div id=\"%s\">\n", fnParamDivIDs[i]);
      }
      client.printf("<label for=\"%s\" id=\"%s\">%s</label>\n", configIDs[n], functionTimeLblIDs[i], functionPNames[i][fNum]);
    }
    fVal = cfgHtmlSelect(client, n, functionParamLabels, functionParamIDs, functionParamNumEntries, file);

    n++;
    constVal = getLine(file, true);
    if (fVal == functionParamIDs[0]) {
      client.printf("<input type=\"number\" name=\"%s\" id=\"%s\" value=\"%s\" step=\"any\" min=\"-%u\" max=\"%u\">\n", configIDs[n], configIDs[n], constVal, maxNum, maxNum);
    } else {
      client.printf("<input type=\"number\" name=\"%s\" id=\"%s\" value=\"%s\" step=\"any\" min=\"-%u\" max=\"%u\" style=\"display: none;\">\n", configIDs[n], configIDs[n], constVal, maxNum, maxNum);
      if (fVal != "") paramShowLUT[i] = true;
    }

    n++;
    cfgLUTSelect(client, n, _LED._nLUT, file);
    n++;

    client.println("</div>");
  }

  client.println("<h3>Delays</h3>");

  //Add in the delay options.
  for (uint8_t i = 0; i<3; i++) {
    float thisV;
    int32_t v = getxkFloat(file);
    thisV = (float) v/1000;
    if (i<_LED._SSz) {
      if (_LED._SSz == 1) {
        client.printf("<label for=\"%s%i\">Value Delay:</label>\n", configIDs[n], i);
      } else {
        client.printf("<label for=\"%s%i\">%s Delay:</label>\n", configIDs[n], i, letters[i]);
      }
      client.printf("<input type=\"number\" name=\"%s%i\" id=\"%s%i\" step=\"any\" value=\"%f\" min=\"-%u\" max=\"%u\">\n", configIDs[n], i, configIDs[n], i, thisV, maxNum, maxNum);
    } else {
      client.printf("<input type=\"hidden\" name=\"%s%i\" id=\"%s%i\" step=\"any\" value=\"%f\">\n", configIDs[n], i, configIDs[n], i, thisV);
    }
    client.println(br);
  }
  if (file) file.read(); //Flush out the final newline.
  n++;

  client.println("<hr>");  
  client.printf("<label for=\"%s\">Number of chain elements:</label>\n", configIDs[n]);
  uint8_t numChainElem = 1;
  if (file) {
    numChainElem = file.read();
    file.read(); //Read extra character to remove the \n
  }

  bool isAutomatic = true;
  if (getLine(file, false) == "M") {
    isAutomatic = false;
    client.printf("<input type=\"number\" name=\"%s\" id=\"%s\" max=\"%u\" min=\"1\" value=\"%u\">\n", configIDs[n], configIDs[n], _LED._maxManLinks, numChainElem);
    n++;
    client.println(br);
    client.printf("<p>%s:\n", configNames[n]);
    client.println("<input type=\"radio\" name=\"A\" id=\"MA\" value=\"A\" />");
    client.println("<label for=\"MA\">Automatic</label>");
    client.println("<input type=\"radio\" name=\"A\" id=\"MM\" value=\"M\" checked />");
    client.println("<label for=\"MM\">Manual</label></p>");
  } else {
    client.printf("<input type=\"number\" name=\"%s\" id=\"%s\" max=\"%u\" min=\"1\" value=\"%u\">\n", configIDs[n], configIDs[n], _LED._maxAutoLinks, numChainElem);
    n++;
    client.println(br);
    client.printf("<p>%s:\n", configNames[n]);
    client.println("<input type=\"radio\" name=\"A\" id=\"MA\" value=\"A\" checked/>");
    client.println("<label for=\"MA\">Automatic</label>");
    client.println("<input type=\"radio\" name=\"A\" id=\"MM\" value=\"M\" />");
    client.println("<label for=\"MM\">Manual</label></p>");
  }
  n++;

  client.println("<div id=\"chainCont\">");

  //Automatic increments.
  client.println("<hr>");

  if (isAutomatic) {
    client.println("<div id=\"autoHeader\" style=\"display: block;\">");
  } else {
    client.println("<div id=\"autoHeader\" style=\"display: none;\">");
  }
  client.println("<h3>Chain link delays</h3>");

  client.printf("<label for=\"%s\">%s</label>\n", configIDs[n], configNames[n]);
  valSel = cfgHtmlSelect(client, n, inputLabels, inputIDs, inputNumEntries, file);
  n++;

  client.println(br);
  if (valSel == inputIDs[0]) {
    client.println("<div id=\"ALC\">");
  } else {
    client.println("<div id=\"ALC\" style=\"display: none;\">");
  }
  client.printf("<label for=\"%s\">Constant Value:</label>\n", configIDs[n]);

  constVal = getLine(file, true);

  client.printf("<input type=\"number\" name=\"%s\" id=\"%s\" value=\"%s\" step=\"any\" min=\"-%u\" max=\"%u\">\n", configIDs[n], configIDs[n], constVal, maxNum, maxNum);
  n++;
  client.println("</div>");

  if (valSel == inputIDs[1]) {
    client.println("<div id=\"ALL\">");
  } else {
    client.println("<div id=\"ALL\" style=\"display: none;\">");
  }
  client.printf("<label for=\"%s\">Delay look up table</label>\n", configIDs[n]);
  cfgLUTSelect(client, n, _LED._nLUT, file);
  n++;
  client.println("</div>");

  client.println("<hr>");
  client.println("</div>");
  client.println("<label for=\"LS\">Configure Chain Link:</label>");  //Note: skipped this one in the configIDs and configNames because we don't actually use/parse it at all. It's simply here to manage the javascript.
  client.println("<select name=\"LS\" id=\"LS\">");
  client.println("</select>");
  client.println(br);
  client.println("<p>Active channels for this link:</p>");
  client.println("</div>");
  client.println("</fieldset>");
  client.println("<p>");
  for (uint8_t i = 1; i<_LED._nChain+1; i++) {
    if (i != CN) {
      client.printf("<a href=\"configure?%u\">Edit Chain %u</a>", i, i);
      client.println(br);
    }
  }
  client.println("</p>");
  client.println("<h2>Configuration Password</h2>");
  client.println("<label for=\"password\">Password:</label>");
  client.println("<input type=\"password\" id=\"pass\" name=\"pass\">");
  client.println(br);
  client.println("<input type=\"submit\" value=\"Submit\">");

  client.println("</form>");
  client.println("<script>");
  // 1. Define data mapping keys to arrays of options
  client.printf("const numChan = %d;\n", _LED._nChan);
  client.printf("const setSize = %d;\n", _LED._SSz);
  client.printf("const numSet = %d;\n", _LED._nChan/_LED._SSz);
  // List of Lists. Outer list is link numbers, inner list is channel selections.
  client.println("var selectSeed = [");

  uint8_t c = 0;
  if (file) c = file.read();

  uint8_t cCtr = 0;
  uint8_t setCtr = 0;

  for (uint8_t j = 0; j < numChainElem; j++) {
    client.print("[");
    for (uint8_t i = 0; i < _LED._nChan; i++) {
      // One entry here per set.
      if (setCtr >= _LED._SSz) setCtr = 0; //Reset the set counter; we only write out results on 0's
      if (cCtr >= 8) { //Need a new pack from which to pull values.
        if (file) c = file.read();
        cCtr = 0;
      }
      // Figure out this selection and prep for the next one.
      uint8_t thisSel = c/packVals[cCtr]; //Will either result in a 1 or a 0.
      c = c%packVals[cCtr]; //Remainder so next one is either a 1 or a 0.

      if (!setCtr) {
        //This is the first channel entry for the set.
        client.print(thisSel);
        if (i < _LED._nChan-_LED._SSz) client.print(", ");
      }
      cCtr++;
      setCtr++;
    }
    client.print("]");
    if (j < numChainElem-1) {
      client.println(",");
      //Do a single read so we pull the newline out of the file.
      if (file) {
        file.read(); //newline
        c = file.read(); //first pack of our new chain link
      } else {
        c = 0; //Not sure this is 100% necessary since I think all of the math above just leave c permanently at 0.
      }
    }

    cCtr = 0;
    setCtr = 0;
  }
  client.println("];");
  n++;

  //Do a single read to read the newline at the end of the line.
  if (file) file.read();

  //[1, 0, 0, 0],
  //[0, 1, 0, 0],
  //[0, 0, 1, 0],
  //[0, 0, 0, 1]];
  // Similar. Outer: link number, inner is a list of [offsets and multipliers for each set, time offset, time multiplier].
  client.println("var manChainData = [");
  for (uint8_t j = 0; j < numChainElem; j++) {
    client.print("[");
    for (uint8_t i = 0; i < 9; i++) { //offset, multiplier, delay per set. Populate for 3-size sets regardless of sizesize being 3 / 1.
      // Get a x1k float value and print it.
      float TF;
      if (file) {
        int32_t TV = getxkFloat(file);
        TF = (float)TV/1000;
      } else {
        TF = 0;
        if (i == 1 || i == 4 || i == 7) TF = 1;
      }
      String thisFloat = String(TF, 3);
      client.print(thisFloat);
      if (i < 9) {
        client.print(", ");
      }
    }
    client.print("]");
    if (j < numChainElem-1) {
      client.println(",");
      if (file) file.read();
    }
  }
  client.println("];");

  client.println("const manChainElem = [");
  for (uint8_t i = 0; i < 3; i++) {
    if (_LED._SSz == 1) {
      client.printf("[\"%s\", \"%s %s\", \"%s\", \"%s\"]", configIDs[n], "Value", "Offset:", "Multiplier:", "Delay:");
    } else {
      client.printf("[\"%s\", \"%s %s\", \"%s\", \"%s\"]", configIDs[n], letters[i], "Offset:", "Multiplier:", "Delay:");
    }
    if (i < 3) {
      client.println(",");
    }
  }
  client.println("];");
  n++;

  // 1a. Make our create functions for adding elements.
  client.println("function addChainElem(i, isAuto){");
  //Adds a single entry set with id number i.
  //Make sure i is handed as an int.
  client.println("const istr = i.toString();");
  client.println("n=i-1;");
  client.println("const iMinusOne = n.toString();");
  client.println("const thisDiv = document.createElement(\"div\");");
  client.println("thisDiv.id = \"div\"+istr;");
  client.println("thisDiv.style.display = 'none';");
  client.println("chainCont.appendChild(thisDiv);");
  //Check if we have seed data for this chain element. If not, add an entry.
  client.println("while (i >= selectSeed.length) {");
  client.println("var newArr = new Array(numChan).fill(0);");
  client.println("selectSeed.push(newArr);");

  client.print("manChainData.push([");
  for (int i = 0; i < _LED._SSz+1; i++) {
    client.print("0, 1");
    if (i < _LED._SSz) {
      client.print(", ");
    }
  }
  client.println("]);");


  client.println("}");
  //Add checkboxes for each channel.
  client.println("for (var j = 0; j < numSet; j++) {");
  client.println("const jstr = j.toString();");
  client.println("const thisCheckbox = document.createElement(\"input\");");
  client.println("thisCheckbox.type = \"checkbox\";");
  client.printf("thisCheckbox.id = \"%s\" + iMinusOne + \"-\" + jstr;\n", configIDs[n-2]);
  client.printf("thisCheckbox.name = \"%s\" + iMinusOne + \"-\" + jstr;\n", configIDs[n-2]);
  client.println("if (selectSeed[i-1][j]) thisCheckbox.checked = true;");
  client.println("const thisLabel = document.createElement(\"label\");");
  client.printf("thisLabel.htmlFor = \"%s\" + iMinusOne + \"-\" + jstr;\n", configIDs[n-2]);
  client.print("thisLabel.innerHTML = \"");
  client.print(chanLbl);
  client.println(" \" + jstr;");
  client.println("thisDiv.appendChild(thisCheckbox);");
  client.println("thisDiv.appendChild(thisLabel);");
  client.println("}");
  client.println("const manDiv = document.createElement(\"div\");");
  client.println("manDiv.id = \"manDiv\"+istr;");
  client.println("if (isAuto) manDiv.style.display = 'none';");
  client.println("thisDiv.appendChild(manDiv);");
  client.println("var j = 0;");
  client.println("manChainElem.forEach(function (item) {");
  client.println("for (var a=1; a<4; a++) {");
  client.println("jstr = j.toString();");
  client.println("const newLabel = document.createElement(\"label\");");
  client.println("thisID = item[0]+iMinusOne+\"-\"+jstr");
  client.println("newLabel.htmlFor = thisID;");
  client.println("const newInput = document.createElement(\"input\");");
  client.println("if (j>=setSize*3) {");
  client.println("newInput.type = \"hidden\";");
  client.println("} else {");
  client.println("newLabel.innerHTML = item[a];");
  client.println("newInput.type = \"number\";");
  client.println("}");
  client.println("newInput.name = thisID;");
  client.println("newInput.id = thisID;");
  client.println("newInput.step = \"any\";");
  client.println("newInput.value = manChainData[i-1][j];");
  client.printf("newInput.min = -%u;\n", maxNum);
  client.printf("newInput.max = %u;\n", maxNum);
  client.println("manDiv.appendChild(newLabel);");
  client.println("manDiv.appendChild(newInput);");
  client.println("j++;");
  client.println("}");
  client.println("const newBR = document.createElement(\"br\");");
  client.println("manDiv.appendChild(newBR);");
  client.println("});");
  //Now, add an option to the chain link edit.
  client.println("const LS = document.getElementById(\"LS\");");
  client.println("const linkOpt = document.createElement(\"option\");");
  client.println("linkOpt.value = istr;");
  client.println("linkOpt.id = \"LS\" + istr;");
  client.println("linkOpt.innerHTML = istr;");
  client.println("LS.appendChild(linkOpt);");
  client.println("}");
  // 1b. Make a destroy function for reducing the number of chain elements.
  client.println("function removeChainElem(i){");
  client.println("const istr = i.toString();");
  client.println("document.getElementById(\"div\"+istr).remove();");
  client.println("document.getElementById(\"LS\"+istr).remove();");
  client.println("}");
  // 2. Target the DOM elements
  static const char* getNames[] = {"configTypeAuto", "configTypeMan", "autoHeader", "targetNum", "chainCont", "chainEdit", "valSrc", "timeSrc", "DTP1", "DTP2", "VF", "TF", "FTP1L", "FTP2L", "FTP3L", "AS", fnParamDivIDs[0], fnParamDivIDs[1], fnParamDivIDs[2]};
  static const char* getIDs[] = {"MA", "MM", "autoHeader", "N", "chainCont", "LS", "SV", "ST", "DTP1", "DTP2", "VF", "TF", "FTP1L", "FTP2L", "FTP3L", "AS", fnParamDivIDs[0], fnParamDivIDs[1], fnParamDivIDs[2]};
  for (int i = 0; i<19; i++) {
    client.printf("const %s = document.getElementById(\"%s\");\n", getNames[i], getIDs[i]);
  }
  client.println("var actualNum = parseInt(targetNum.value);");
  // Spawn the correct number of chain elements.
  client.println("for (var i = 1; i <= parseInt(actualNum); i++) {");
  client.println("addChainElem(i, configTypeAuto.checked);");
  client.println("}");
  // Show the default first div.
  client.println("const thisDiv = document.getElementById(\"div1\");");
  client.println("thisDiv.style.display = 'block';");
  // Hide the function parameter input dropdowns.
  if (!paramShowLUT[0]) client.println("FTP1L.style.display = 'none';");
  if (!paramShowLUT[1]) client.println("FTP2L.style.display = 'none';");
  if (!paramShowLUT[2]) client.println("FTP3L.style.display = 'none';");
  // 3. Listen for changes on the auto/manual radio button.
  client.println("configTypeAuto.addEventListener(\"change\", function () {");
  client.println("autoHeader.style.display = 'block';");
  client.println("for (var i = 1; i <= actualNum; i++) {");
  client.println("const thisVar = document.getElementById(\"manDiv\"+i.toString());");
  client.println("thisVar.style.display = 'none';");
  client.println("}");
  client.printf("targetNum.max = %u;\n", _LED._maxAutoLinks);
  client.println("});");
  client.println("configTypeMan.addEventListener(\"change\", function () {");
  client.println("autoHeader.style.display = 'none';");
  client.println("for (var i = 1; i <= actualNum; i++) {");
  client.println("const thisVar = document.getElementById(\"manDiv\"+i.toString());");
  client.println("thisVar.style.display = 'block';");
  client.println("}");
  client.printf("targetNum.max = %u;\n", _LED._maxManLinks);
  client.println("});");
  // 4. Listen for changes on the number of chain elements.
  client.println("targetNum.addEventListener(\"change\", function() {");
  client.println("const target = parseInt(this.value);");
  client.println("if (target > actualNum) {");
  client.println("for (var i = actualNum + 1; i <= target; i++) {");
  client.println("addChainElem(i, configTypeAuto.checked);");
  client.println("}");
  client.println("} else {");
  client.println("for (var i = target + 1; i <= actualNum; i++) {");
  client.println("removeChainElem(i);");
  client.println("}");
  client.println("}");
  client.println("actualNum = target;");
  client.println("});");
  // 5. Listen for change on the chain link config.
  client.println("chainEdit.addEventListener(\"change\", function() {");
  client.println("const chainNum = parseInt(this.value);");
  client.println("for (var i = 1; i <= actualNum; i++) {");
  client.println("const thisDiv = document.getElementById(\"div\"+i.toString());");
  client.println("if (chainNum == i) {");
  client.println("thisDiv.style.display = 'block';");
  client.println("} else {");
  client.println("thisDiv.style.display = 'none';");
  client.println("}");
  client.println("}");
  client.println("});");
  // 6. Listen for changes in the value source.
  client.println("valSrc.addEventListener(\"change\", function() {");
  client.println("const val = this.value;");
  client.println("vc = document.getElementById(\"DVC\");");
  client.println("vl = document.getElementById(\"DVL\");");
  client.println("vc.style.display = 'none';");
  client.println("vl.style.display = 'none';");
  client.println("switch (val) {");
  client.println("case \"c\":");
  client.println("vc.style.display = 'block';");
  client.println("break;");
  client.println("case \"l\":");
  client.println("vl.style.display = 'block';");
  client.println("break;");
  client.println("}");
  client.println("});");
  // 6a. Listen for changes in the auto increment source.
  client.println("AS.addEventListener(\"change\", function() {");
  client.println("const val = this.value;");
  client.println("ac = document.getElementById(\"ALC\");");
  client.println("al = document.getElementById(\"ALL\");");
  client.println("ac.style.display = 'none';");
  client.println("al.style.display = 'none';");
  client.println("switch (val) {");
  client.println("case \"c\":");
  client.println("ac.style.display = 'block';");
  client.println("break;");
  client.println("case \"l\":");
  client.println("al.style.display = 'block';");
  client.println("break;");
  client.println("}");
  client.println("});");

  // Listen for changes in the function input field.
  client.printf("%s.addEventListener(\"change\", function() {\n", "TF");
  client.println("const v = this.value;");
  client.println("switch (v) {");
  client.println("case \"0\":");
  for (uint8_t k=0; k<fnNumParam; k++) {
    client.printf("%s.style.display = 'none';\n",fnParamDivIDs[k]);
  }
  client.println("break;");
  for (int j = 0; j < functionNumEntries; j++) {
    client.printf("case \"%s\":\n", functionIDs[j]);
    for (uint8_t k=0; k<fnNumParam; k++) {
      if (functionPNames[k][j] == "") {
        client.printf("%s.style.display = 'none';\n",fnParamDivIDs[k]);
      } else {
        client.printf("%s.style.display = 'block';\n",fnParamDivIDs[k]);
        client.printf("%s.innerHTML = \"%s\";\n", functionTimeLblIDs[k], functionPNames[k][j]);
      }
    }
    client.println("break;");
  }
  client.println("}");
  client.println("});");

  // Listen for changes to the parameter source options.
  static const char* paramLstn[] = {
    "FTP1",
    "FTP2",
    "FTP3"
  };

  static const char* suffixList[] = {
    "C",
    "L"
  };

  for (int i = 0; i < 3; i++) {
    client.printf("%s.addEventListener(\"change\", function() {\n", paramLstn[i]);
    client.println("const v = this.value;");
    client.println("switch (v) {");
    for (int j = 0; j < functionParamNumEntries; j++) {
      client.printf("case \"%s\":\n", functionParamIDs[j]);
      if (j == 0) {
        //The constant option.
        for (int k = 0; k < 2; k++) {
          client.printf("e = document.getElementById(\"%s%s\");\n", paramLstn[i], suffixList[k]);
          if (k == 0) {
            client.println("e.style.display = \"inline flow-root\";");
          } else {
            client.println("e.style.display = \"none\";");
          }
        }
      } else {
        //The LUT option.
        for (int k = 0; k < 2; k++) {
          client.printf("e = document.getElementById(\"%s%s\");\n", paramLstn[i], suffixList[k]);
          if (k != 0) {
            client.println("e.style.display = \"inline flow-root\";");
          } else {
            client.println("e.style.display = \"none\";");
          }
        }
      }
      client.println("break;");
    }
    client.println("}");
    client.println("});");
  }


  client.println("</script>");
  if (POSTResult != "") {
    client.print("<p><span class=\"alert\">");
    client.print(POSTResult);
    client.println("</span></p>");
  }
  htmlFooter(client);
}

String StuServer::parseConfig(String &line)
{
  line.trim();

  // Check the password and do nothing if not right.
  if (!checkPassword(line)) {
    String POSTResult = "Wrong Password";
    return POSTResult;
  }

  Serial.println();
  Serial.println();
  String POSTResult = "";

  //New approach: Find the value and write it out to the file in order.
  //Get the chain number.
  String chainNum = findVal(line, "CN");

  String thisChainFile = "/config"+chainNum+".txt";

  File file = LittleFS.open(thisChainFile, FILE_WRITE); //config + the chain number.
  String thisRes = "";
  uint8_t nLink = 0;

  for (uint8_t i = 0; i < numConfigIDElem; i++) {
    thisRes = findVal(line, configIDs[i]);

    //Need to parse IAW the datatypes.
    switch (i) {
      case 1:
      case 6:
      case 9:
      case 12:
      case 18:
      {
        //float value. Save as a long that's 1000 times the value provided (So, keeping three decimal places.)
        putxkFloat(file, thisRes);
        file.write('\n');
        break;
      }

      case 2:
      case 7:
      case 10:
      case 13:
      case 15:
      case 19:
      {
        //UInt value. (uint8_t)
        uint8_t thisVal = thisRes.toInt();
        if (file) file.write(thisVal);
        if (file) file.write('\n');

        //If this is the number of links, then assign that value for later use. Note initially numLinks is the only UInt but implement the test just in case that changes later.
        if (configIDs[i] == "N") {
          nLink = thisVal;
          Serial.printf("num links: %u\n", nLink);
        }
        break;
      }

      case 3:
      case 14:
      {
        //Lines of multiple 1kfloats.
        uint8_t numElem = 6;
        if (i == 14) numElem = 3;

        for (uint8_t j=0; j<numElem; j++) {
          String subkey = configIDs[i]+(String)j;
          thisRes = findVal(line, subkey);
          //Convert and multiply by 1k.
          putxkFloat(file, thisRes);
        }
        file.write('\n');
        break;
      }

      case 20:
      {
        //This is the extra fun one where we pack a bunch of bits corresponding to channel selections.
        uint8_t thisPack = 0;
        uint8_t packCounter = 0;

        //Iterate through each link.
        for (uint8_t n=0; n<nLink; n++) {
          //Iterate through all of our channel sets.
          for (uint16_t j=0; j<_LED._nChan/_LED._SSz; j++) {
            //Need to set the value per set.
            //May be less efficient to do this as a loop instead of assuming that sets will always only be 1 or 3 - but trying to program for not having to refactor later if we do introduce another set size.
            uint8_t setSel = 0;
            String subKey = configIDs[i]+(String)n+"-"+(String)j;
            if (findVal(line, subKey) != "") setSel = 1;

            for (uint8_t s=0; s<_LED._SSz; s++) {
              thisPack += setSel*packVals[packCounter];
              packCounter++;
              if (packCounter > 7) {
                //We've filled up this pack.
                file.write(thisPack);
                thisPack = 0;
                packCounter = 0;
              }
            }
          }
          //End of the link. Print the trailing pack and a newline for the next link.
          file.write(thisPack);
          thisPack = 0;
          packCounter = 0;
          file.write('\n');
        }
        break;
      }

      case 21:
      {
        //M values. Save as 9 x1k longs, but do it for [nLinks] number of lines.
        //Note: the findVal from above will have failed because our keys are broken out into multiple.
        for (uint8_t n=0; n<nLink; n++) {
          for (uint8_t j=0; j<9; j++) {
            String subkey = configIDs[i]+(String)n+"-"+(String)j;
            thisRes = findVal(line, subkey);
            putxkFloat(file, thisRes);
          }
          file.write('\n');
        }
        break;
      }

      default:
      {
        //string.
        putLine(file, thisRes);
        break;
      }
    }
  }

  file.close();
  //Re-initialize hardware.
  _LED.begin();
  return POSTResult;
}

void StuServer::indexPage(WiFiClient client)
{
  String title = "Index";
  htmlHeader(client, title);
  _LED.printStatus(client);
  htmlFooter(client);
}

void StuServer::setupPage(WiFiClient client, String POSTResult)
{
  String title = "Setup";
  htmlHeader(client, title, POSTResult);

  client.println("<h1>Hardware Setup</h1>");
  client.println("<form method=\"post\" action=\"setup\">");
  client.println("<p>Note: Input a 0 to indicate not used</p>");

  client.printf("<label for=\"%s\">%s</label>\n",
                setupIDs[0], setupLabels[0]);
  client.printf("<select name=\"%s\" id=\"%s\">\n", setupIDs[0], setupIDs[0]);
  for (uint8_t i=0;i<numLightModes;i++) {
    if (i == _LED._lightGain) {
      client.printf("<option value=\"%u\" selected>%s</option>\n", i, lightModes[i]);
    } else {
      client.printf("<option value=\"%u\">%s</option>\n", i, lightModes[i]);
    }
  }
  client.println("</select>");
  client.println(br);

  client.printf("<label for=\"%s\">%s</label>\n",
                setupIDs[0], setupLabels[0]);
  client.printf("<select name=\"%s\" id=\"%s\">\n", setupIDs[0], setupIDs[0]);
  for (uint8_t i=0;i<numTempUnits;i++) {
    if (i == _LED._lightGain) {
      client.printf("<option value=\"%u\" selected>%s</option>\n", i, tempUnits[i]);
    } else {
      client.printf("<option value=\"%u\">%s</option>\n", i, tempUnits[i]);
    }
  }
  client.println("</select>");
  client.println(br);

  for (uint8_t i = 2; i < setupNumEntries; i++) {
    uint8_t thisSavedVal = 0;
    uint8_t thisMaxVal = 0;

    switch (i) {
      case 2:
        thisSavedVal = _LED._5947NUM;
        thisMaxVal = _LED._maxTLC5947;
        break;
      case 3:
        thisSavedVal = _LED._59711NUM;
        thisMaxVal = _LED._maxTLC59711;
        break;
      case 4:
        thisSavedVal = _LED._nChain;
        thisMaxVal = _LED._maxChain;
        break;
      case 5:
        thisSavedVal = _LED._nLUT;
        thisMaxVal = _LED._maxLUT;
        break;
    }

    client.printf("<label for=\"%s\">%s (max %u)</label>\n",
      setupIDs[i], setupLabels[i], thisMaxVal);
    client.printf("<input type=\"number\" name=\"%s\" id=\"%s\" value=\"%u\" max=\"%u\" min=\"0\">\n",
      setupIDs[i], setupIDs[i], thisSavedVal, thisMaxVal);
    client.println(br);
  }


  uint8_t outCfg = _LED._outCfg;
  client.println("<h2>Output Configuration</h2>");
  client.println("<label for=\"outCfg\">Output Configuration:</label>");
  client.println("<select name=\"outCfg\" id=\"outCfg\">");
  if (!outCfg)
  {
    client.println("<option value=\"RGB\" selected>RGB Sets</option>");
    client.println("<option value=\"S\">Single Outputs</option>");
    client.println("<option value=\"D\">DDP (Distributed Display Protocol) Direct RGB</option>");
  } else if (outCfg == 1) {
    client.println("<option value=\"RGB\">RGB Sets</option>");
    client.println("<option value=\"S\" selected>Single Outputs</option>");
    client.println("<option value=\"D\">DDP (Distributed Display Protocol) Direct RGB</option>");
  } else {
    client.println("<option value=\"RGB\">RGB Sets</option>");
    client.println("<option value=\"S\">Single Outputs</option>");
    client.println("<option value=\"D\" selected>DDP (Distributed Display Protocol) Direct RGB</option>");
  }
  client.println("</select>");

  client.println("<h2>Configuration Password</h2>");
  client.println("<label for=\"password\">Password:</label>");
  client.println("<input type=\"password\" id=\"pass\" name=\"pass\">");
  client.println(br);
  client.println("<input type=\"submit\" value=\"Submit\">");
  client.println("</form>");
  htmlFooter(client);
}

String StuServer::parseSetup(String &line)
{
  line.trim();

  // Check the password and do nothing if not right.
  if (!checkPassword(line)) {
    String POSTResult = "Wrong Password";
    return POSTResult;
  } 
  unsigned int startIndex = 0; //The string we get actually starts with two newlines.
  unsigned int endIndex = 0;
  
  Serial.println();
  Serial.println();
  String POSTResult = "";

  //New approach: Find the value and write it out to the file in order.
  File file = LittleFS.open("/setup.txt", FILE_WRITE);
  String thisRes = "";

  for (uint8_t i = 0; i < setupNumEntries; i++) {
    String s = findVal(line, setupIDs[i]);
    uint8_t n = s.toInt();
    file.write(n);
  }

  //Also write the outCfg.
  String s = findVal(line, "outCfg");
  if (s == "RGB") {
    file.write(0);
  } else if (s == "S") {
    file.write(1);
  } else {
    file.write(2);
  }

  //I don't think I need the trailing \n on the last line?
  file.close();

  //Re-initialize hardware.
  _LED.begin();
  return POSTResult;
}

void StuServer::LUTPage(WiFiClient client, String POSTResult)
{
  String LUTNum = "1";
  uint8_t LN = _GETParam.toInt();
  if (LN > 0 && LN <= 10) {
    LUTNum = _GETParam;
  } else {
    LN = 1;
  }
  String thisLUTFile = "/LUT"+LUTNum+".txt";
  File file = LittleFS.open(thisLUTFile);

  //Find out what sensors we have and populate them in the list.
  Serial.println("Getting number of sensors");
  //_LED._s->verifyDeviceCount();
  //Serial.println(_LED._s->getDeviceCount());

  uint8_t numSensors = _LED._s->getDS18Count();  // Might need to do getDeviceCount instead.
  //Serial.println(numSensors); //Do another start maybe??
  //If there's nothing on the bus, it seems to spam a large number of sensors (120).
  if (numSensors > _LED._maxTemp) {
    Serial.printf("Found %u; more than the max allowed number of sensors. Ignoring the bus.\n", numSensors, _LED._maxTemp);
    numSensors = 0; //TODO: Make this zero after we get real sensors a remove the fake ones below.
  }

  //TODO: Going to need to debug this code when we get real sensors.
  DeviceAddress tempIDs[numSensors] = {};
  if (numSensors > 0) {
    DeviceAddress thisAddress;
    for (uint8_t i = 0; i < numSensors; i++) {
      //Serial.printf("Getting address for device # %u\n", i);
      _LED._s->getAddress(thisAddress, i);
      for (uint8_t j=0;j<8;j++) {
        tempIDs[i][j] = thisAddress[j];
        //Serial.print(thisAddress[j]);
      }
      //Serial.println();
    }
  }

  //TODO: Once we get real sensors, comment these lines out.
  //Add a couple fake addresses. Copied from fomr example code so I think these are realistic.
  /*
  numSensors = 2;
  DeviceAddress tempID1 = { 0x28, 0x1D, 0x39, 0x31, 0x2, 0x0, 0x0, 0xF0 };
  DeviceAddress tempID2 = { 0x28, 0x3F, 0x1C, 0x31, 0x2, 0x0, 0x0, 0x2 };
  for (uint8_t j=0;j<8;j++) {
    tempIDs[0][j] = tempID1[j];
  }
  for (uint8_t j=0;j<8;j++) {
    tempIDs[1][j] = tempID2[j];
  }
  */
  //TODO Once we have real sensor, comment out the fake addresses above.

  uint8_t n = 0; //Counter for our input IDs.

  String title = "Input Look Up Tables";
  htmlHeader(client, title, POSTResult);

  client.println("<h1>Input Look Up Tables</h1>");
  client.printf("<form method=\"post\" action=\"LUT?%s\">\n", LUTNum);
  client.printf("<input type=\"hidden\" id=\"LN\" name=\"LN\" value=\"%u\">\n", LN);
  client.println("<p>For LEDs, output range is 0-265.<br>For function parameters and delays, outputs are in seconds.</p>");
  client.println("<fieldset>");
  client.printf("<legend>Look Up Table #%s</legend>\n", LUTNum);
  client.printf("<label for=\"%s\">%s</label>\n", LUTIDs[n], LUTlabels[n]);
  client.printf("<select name=\"%s\" id=\"%s\">\n", LUTIDs[n], LUTIDs[n]);

  String inVal = getLine(file, false);
  for (uint8_t i=0; i<LUTInputNumEntries; i++) {
    if (inVal == LUTInputIDs[i]) {
      client.printf("<option value=\"%s\" selected>%s</option>\n", LUTInputIDs[i], LUTInputLabels[i]);
    } else {
      client.printf("<option value=\"%s\">%s</option>\n", LUTInputIDs[i], LUTInputLabels[i]);
    }
  }
  client.println("</select>");
  client.println(br);
  n++;

  if (inVal == LUTInputIDs[n]) {
    client.printf("<div id=\"D%s\">\n", LUTInputIDs[n]);
  } else {
    client.printf("<div id=\"D%s\" style=\"display: none;\">\n", LUTInputIDs[n]);
  }

  client.printf("<label for=\"%s\">%s</label>\n", LUTIDs[n], LUTlabels[n]);
  client.printf("<select name=\"%s\" id=\"%s\">\n", LUTIDs[n], LUTIDs[n]);

  String thisSensor = getAddrString(file);
  //Serial.println(thisSensor);
  client.printf("<option value=\"%s\">%s</option>\n", LUTInputIDs[0], LUTInputLabels[0]);

  for (uint8_t i=0; i<numSensors; i++) {
    String s = _LED.address2String(tempIDs[i]);
    //Serial.printf("Address for discovered device %u: %s\n", i, s.c_str());
    //Serial.println(esp_get_free_heap_size());
    if (thisSensor == s) {
      client.printf("<option value=\"%s\" selected>%s</option>\n", s.c_str(), s.c_str()); //weird I had to do the c_str, but ok.
    } else {
      client.printf("<option value=\"%s\">%s</option>\n", s.c_str(), s.c_str());
    }
  }
  client.println("</select>");
  client.println("</div>");
  n++;

  if (inVal == LUTInputIDs[n]) {
    client.printf("<div id=\"D%s\">\n", LUTInputIDs[n]);
  } else {
    client.printf("<div id=\"D%s\" style=\"display: none;\">\n", LUTInputIDs[n]);
  }

  client.printf("<label for=\"%s\">%s</label>\n", LUTIDs[n], LUTlabels[n]);
  client.printf("<select name=\"%s\" id=\"%s\">\n", LUTIDs[n], LUTIDs[n]);
  uint8_t thisID = 0;
  if (file) {
    thisID = file.read();
    file.read(); //The newline.
  }

  client.printf("<option value=\"%u\">%s</option>\n", 0, LUTInputLabels[0]);

  for (uint8_t i=1; i<numLight+1; i++) {
    if (thisID == i) {
      client.printf("<option value=\"%u\" selected>%s</option>\n", i, lightNames[i-1]);
    } else {
      client.printf("<option value=\"%u\">%s</option>\n", i, lightNames[i-1]);
    }
  }
  client.println("</select>");
  client.println("</div>");
  n++;

  if (inVal == LUTInputIDs[n]) {
    client.printf("<div id=\"D%s\">\n", LUTInputIDs[n]);
  } else {
    client.printf("<div id=\"D%s\" style=\"display: none;\">\n", LUTInputIDs[n]);
  }

  client.printf("<label for=\"%s\">%s</label>\n", LUTIDs[n], LUTlabels[n]);
  client.printf("<select name=\"%s\" id=\"%s\">\n", LUTIDs[n], LUTIDs[n]);
  if (file) {
    thisID = file.read();
    file.read(); //The newline.
  }
  client.printf("<option value=\"%u\">%s</option>\n", 0, LUTInputLabels[0]);

  uint8_t RGBCtr = 1;
  uint8_t letterCtr = 0;
  uint8_t maxNum = (maxDDPChan*3)+1;

  for (uint8_t i=1; i<maxNum; i++) {
    String thisEntry = letters[letterCtr] + (String)RGBCtr;
    if (thisID == i) {
      client.printf("<option value=\"%u\" selected>%s</option>\n", i, thisEntry);
    } else {
      client.printf("<option value=\"%u\">%s</option>\n", i, thisEntry);
    }
    if (letterCtr == 2) {
      letterCtr = 0;
      RGBCtr++;
    } else {
      letterCtr++;
    }
  }
  client.println("</select>");
  client.println("</div>");
  //client.println(br);
  n++;

  client.println("<p>Note: Time and Single channel control only use output #1. RGB control uses all three.</p>");
  client.printf("<label for=\"%s\">%s</label>\n", LUTIDs[n], LUTlabels[n]);
  uint8_t tableSize = 1;
  if (file) {
    tableSize = file.read();
    file.read();
  }

  client.printf("<input type=\"number\" name=\"%s\" id=\"%s\" max=\"%u\" min=\"1\" value=\"%u\">\n", LUTIDs[n], LUTIDs[n], _LED._maxLUTEntries, tableSize);
  n++;
  client.println(br);
  client.println("<table id=\"table\">");
  client.println("<tr>");
  client.println("<th>Input Value</th>");
  client.println("<th>Output 1 (R)</th>");
  client.println("<th>Output 2 (G)</th>");
  client.println("<th>Output 3 (B)</th>");
  client.println("</tr>");
  client.println("</table>");
  client.println("</fieldset>");

  client.println("<h2>Configuration Password</h2>");
  client.println("<label for=\"password\">Password:</label>");
  client.println("<input type=\"password\" id=\"pass\" name=\"pass\">");
  client.println(br);
  client.println("<input type=\"submit\" value=\"Submit\">");

  client.println("</form>");

  client.println("<p>");
  for (uint8_t i = 1; i<_LED._nLUT+1; i++) {
    if (i != LN) {
      client.printf("<a href=\"LUT?%u\">Edit LUT %u</a>", i, i);
      client.println(br);
    }
  }
  client.println("</p>");

  client.println("<script>");
  client.println("var lookupSeed = [");

  for (uint8_t i = 0; i<tableSize; i++) {
    client.print("[");
    for (uint8_t j = 0; j<4; j++) {
      uint32_t val = getxkFloat(file);
      float Fval = (float)val/1000;
      client.print(Fval);
      if (j < 3) {
        client.print(", ");
      } else {
        client.print("]");
      }
    }
    if (file) file.read(); //Pull the newline for a new row.
    if (i < tableSize-1) {
      client.println(",");
    } else {
      client.println("];");
    }
  }

  client.println("function addTableEntry(i){");
  client.println("const istr = i.toString();");
  client.println("const thisRow = document.createElement(\"tr\");");
  client.println("thisRow.id = \"row\"+istr;");
  client.println("table.appendChild(thisRow);");
  client.println("while (i >= lookupSeed.length) {");
  client.println("var newArr = new Array(4).fill(0);");
  client.println("lookupSeed.push(newArr);");
  client.println("}");
  client.println("for (var j = 0; j < 4; j++) {");
  client.println("const jstr = j.toString();");
  client.println("const thisTD = document.createElement(\"td\");");
  client.println("const thisIn = document.createElement(\"input\");");
  client.println("thisIn.type = \"number\";");
  client.printf("thisIn.id = \"%s\"+istr+\"-\"+jstr;\n", LUTIDs[n]);
  client.printf("thisIn.name = \"%s\"+istr+\"-\"+jstr;\n", LUTIDs[n]);
  client.println("thisIn.value = lookupSeed[i][j];");
  client.println("thisIn.step = \"any\";");
  client.println("thisTD.appendChild(thisIn);");
  client.println("thisRow.appendChild(thisTD);");
  client.println("}");
  client.println("}");
  client.println("function removeTableEntry(i){");
  client.println("const istr = i.toString();");
  client.println("document.getElementById(\"row\"+istr).remove();");
  client.println("}");
  client.println("const N = document.getElementById(\"N\");");
  client.println("const table = document.getElementById(\"table\");");
  client.println("const I = document.getElementById(\"I\");");
  client.println("var actualNum = parseInt(N.value);");
  client.println("for (var i = 0; i < parseInt(actualNum); i++) {");
  client.println("addTableEntry(i);");
  client.println("}");
  client.println("N.addEventListener(\"change\", function() {");
  client.println("const target = parseInt(this.value);");
  client.println("if (target > actualNum) {");
  client.println("for (var i = actualNum; i < target; i++) {");
  client.println("addTableEntry(i);");
  client.println("}");
  client.println("} else {");
  client.println("for (var i = target; i < actualNum; i++) {");
  client.println("removeTableEntry(i);");
  client.println("}");
  client.println("}");
  client.println("actualNum = target;");
  client.println("});");
  client.println("I.addEventListener(\"change\", function() {");
  client.println("const val = this.value;");

  for (uint8_t i=1; i<LUTInputNumEntries; i++) {
    client.printf("%s = document.getElementById(\"D%s\");\n", LUTInputIDs[i], LUTInputIDs[i]);
    client.printf("%s.style.display = 'none';\n", LUTInputIDs[i]);
  }

  client.println("switch (val) {");

  for (uint8_t i=1; i<LUTInputNumEntries; i++) {
    client.printf("case \"%s\":\n", LUTInputIDs[i]);
    client.printf("%s.style.display = 'block';\n", LUTInputIDs[i]);
    client.println("break;");
  }
  client.println("}");
  client.println("});");
  client.println("</script>");

  htmlFooter(client);
}

String StuServer::parseLUT(String &line)
{
  line.trim();

  // Check the password and do nothing if not right.
  if (!checkPassword(line)) {
    String POSTResult = "Wrong Password";
    return POSTResult;
  }

  Serial.println();
  Serial.println();
  String POSTResult = "";

  //New approach: Find the value and write it out to the file in order.
  //Get the chain number.
  String LUTNum = findVal(line, "LN");

  String thisLUTFile = "/LUT"+LUTNum+".txt";
  File file = LittleFS.open(thisLUTFile, FILE_WRITE);

  if (!file) return "Failed to open LUT file";

  String thisRes = "";

  uint8_t nEntries = 1;

  for (uint8_t i = 0; i < LUTNumEntries; i++) {
    thisRes = findVal(line, LUTIDs[i]);

    //Need to parse IAW the datatypes.
    switch (i) {
      case 2:
      case 3:
      case 4:
      {
        //UInt value. (uint8_t)
        uint8_t thisVal = thisRes.toInt();
        file.write(thisVal);
        file.write('\n');

        nEntries = thisVal;
        break;
      }

      case 5:
      {
        //V values. 4 Values per row & file line.
        //Note: the findVal from above will have failed because our keys are broken out into multiple.
        for (uint8_t n=0; n<nEntries; n++) {
          for (uint8_t j=0; j<4; j++) {
            String subkey = LUTIDs[i]+(String)n+"-"+(String)j;
            thisRes = findVal(line, subkey);
            putxkFloat(file, thisRes);
          }
          file.write('\n');
        }
        break;
      }

      case 1:
      {
        //The temperature value.
        putAddrStr(file, thisRes);
        break;
      }

      default:
      {
        //string.
        putLine(file, thisRes);
        break;
      }
    }
  }

  file.close();
  _LED.begin();
  return POSTResult;
}

void StuServer::htmlHeader(WiFiClient client, String title, String POSTResult)
{
  client.println("HTTP/1.1 200 OK");
  client.println("Content-Type: text/html");
  client.println("Connection: close");
  client.println();
  client.println("<!DOCTYPE html>");
  client.println("<html lang=\"\">");
  client.println("<head>");
  client.println("<meta charset=\"utf-8\">");
  client.print("<title>LED Control - ");
  client.print(title);
  client.println("</title>");
  client.println("<link rel=\"stylesheet\" href=\"style.css\">");
  client.println("<link rel=\"icon\" href=\"favicon.svg\" type=\"image/svg+xcml\">");
  client.println("</head>");
  client.println("<body>");
  client.println("<aside>");
  client.println("<ul>");
  client.println("<li><a href=\"index\">Index</a></li>");
  client.println("<li><a href=\"LUT\">Inputs</a></li>");
  client.println("<li><a href=\"configure\">Configure</a></li>");
  client.println("<li><a href=\"setup\">Setup</a></li>");
  client.println("<li><a href=\"admin\">Admin</a></li>");
  client.printf("<li>Free Memory: %u</li>\n", ESP.getFreeHeap());
  client.printf("<li>Chip Model: %s</li>\n", ESP.getChipModel());
  uint32_t totalBytes = LittleFS.totalBytes();
  uint32_t usedBytes = LittleFS.usedBytes();
  client.printf("<li>Total Space: %u bytes (%.2f MB)</li>\n", totalBytes, totalBytes / 1048576.0);
  client.printf("<li>Used Space:  %u bytes (%.2f MB)</li>\n", usedBytes, usedBytes / 1048576.0);
  client.printf("<li>Free Space:  %u bytes (%.2f MB)</li>\n", (totalBytes - usedBytes), (totalBytes - usedBytes) / 1048576.0);
  client.println("</ul>");
  client.println("</aside>");
  client.println("<div class=\"content\">");
  if (POSTResult != "") {
    client.print("<p><span class=\"alert\">");
    client.print(POSTResult);
    client.println("</span></p>");
  }
}

void StuServer::htmlFooter(WiFiClient client)
{
  client.println("</div>");
  client.println("</body>");
  client.println("</html>");
  // give the web browser time to recieve the data.
  delay(1);
  // close the connection:
  client.stop();
  Serial.println("client disconnected");
}

void StuServer::styleCSS(WiFiClient client)
{
  client.println("HTTP/1.1 200 OK");
  client.println("Content-Type: text/css");
  client.println("Connection: close");
  client.println();
  client.println("aside");
  client.println("{");
  client.println("  position:fixed;");
  client.println("  width: 150px;");
  client.println("  height: 100%;");
  client.println("  top: 0;");
  client.println("  left: 0;");
  client.println("  border: 1px solid #111;");
  client.println("}");
  client.println();
  client.println("aside ul");
  client.println("{");
  client.println("  position: absolute;");
  client.println("  height: 200px;");
  client.println("  top: 50%;");
  client.println("  margin: -100px 0;");
  client.println("}");
  client.println();
  client.println(".content");
  client.println("{");
  client.println("  margin: 30px 220px;");
  client.println("}");
  client.println();
  client.println(".alert");
  client.println("{");
  client.println("  color: red;");
  client.println("}");
  // give the web browser time to recieve the data.
  delay(1);
  // close the connection:
  client.stop();
  Serial.println("client disconnected");
}

void StuServer::favICON(WiFiClient client)
{
  client.println("HTTP/1.1 200 OK");
  client.println("Content-Type: image/svg+xml");
  client.println("Connection: close");
  client.println();
  client.print(favicon_svg);
  // give the web browser time to recieve the data.
  delay(1);
  // close the connection:
  client.stop();
  Serial.println("client disconnected");
}

String StuServer::getLine(File &file, bool convk=false)
{
  String s = "";
  if (!file) return s;
  
  if (!convk) {
    while (file.available()) {
      char c = file.read();
      if (c == '\n') {
        break;
      } else {
        s += c;
      }
    }
    return s;
  } else {
    int32_t v = getxkFloat(file);
    file.read(); //This flushes the newline.
    float thisV = (float) v/1000;
    return String(thisV, 3);
  }
}

void StuServer::putLine(File &file, String line)
{
  //Serial.printf("Writing line: %s\n", line);
  file.print(line);
  file.print('\n');
  return;
}

int32_t StuServer::getxkFloat(File &file)
{
  if (!file) return 0;

  //Value saved as a long.
  //uint8_t byteArray[4];
  //for (uint8_t i=0; i<4;i++) {
  //  byteArray[i] = file.read();
  //}
  
  int32_t l = 0;
  file.read((uint8_t*)&l, sizeof(l));
  //memcpy(l, &byteArray, 4);
  
  return l;
}

void StuServer::putxkFloat(File &file, String value)
{
  float v = value.toFloat();
  int32_t l = v*1000;
  if (file) file.write((uint8_t*)&l, sizeof(l));
  
  
  //uint8_t byteArray[4];
  //memcpy(byteArray, &l, 4);
  //if (file) file.write(byteArray, 4);
}

String StuServer::cfgHtmlSelect(WiFiClient client, uint8_t n, const char* Labels[], const char* IDs[], uint8_t numItems, File &file)
{
  client.printf("<select name=\"%s\" id=\"%s\">\n", configIDs[n], configIDs[n]);
  String thisSavedVal = getLine(file);

  client.println("<option value=\"0\">---Make a Selection---</option>");
  for (int i = 0; i < numItems; i++) {
    String thisEntry = IDs[i];
    if (thisEntry == thisSavedVal) {
     client.printf("<option value=\"%s\" selected>%s</option>\n",
                    IDs[i], Labels[i]);
    } else {
      client.printf("<option value=\"%s\">%s</option>\n",
                    IDs[i], Labels[i]);
    }
  }
  client.println("</select>");
  return thisSavedVal;
}

void StuServer::cfgLUTSelect(WiFiClient client, uint8_t n, uint8_t numItems, File &file)
{
  client.printf("<select name=\"%s\" id=\"%s\">\n", configIDs[n], configIDs[n]);
  uint8_t LUTid = file.read();

  client.println("<option value=\"0\">---Make a Selection---</option>");
  for (int i = 1; i < numItems+1; i++) {
    String thisName = "LUT" + (String)i;
    if (i == LUTid) {
     client.printf("<option value=\"%u\" selected>%s</option>\n",
                    i, thisName);
    } else {
      client.printf("<option value=\"%u\">%s</option>\n",
                    i, thisName);
    }
  }
  client.println("</select>");
  file.read(); //The trailing newline.
}

bool StuServer::checkPassword(String &line)
{
  //Make sure to initiate preferences before calling this and end after calling this.
  //Line is the string of POST parameters.
  unsigned int startIndex = 0; //The string we get actually starts with two newlines.
  unsigned int endIndex = 0;
  String provPass = "";

  while (startIndex < line.length()) {
    if (line.indexOf("&", startIndex) > 0) {
      endIndex = line.indexOf("&", startIndex); //find the end of this value.
    } else {
      endIndex = line.length(); //For the final value we won't find the end based on the &.
    }
    int endKey = line.indexOf("=", startIndex); //end of the key.

    //Test to see if this key is the password.
    if (line.substring(startIndex, endKey) == "pass") {
      //this is the password
      if (endKey+1 <= endIndex) {
        //it's not blank.
        provPass = line.substring(endKey+1,endIndex);
      }
      break;
    }
    //Set a new start for the next parameter.
    startIndex = endIndex + 1;
  }

  Serial.println();
  Serial.print("Provided password was: '");
  Serial.print(provPass);
  Serial.println("'");

  /*
  Serial.print("Saved password is: '");
  Serial.print(_webPass);
  Serial.println("'");
  */
  return (provPass == _webPass);
}

String StuServer::findVal(String &line, String key)
{
  //Make sure to initiate preferences before calling this and end after calling this.
  //Line is the string of POST parameters.
  unsigned int startIndex = 0; //The string we get actually starts with two newlines.
  unsigned int endIndex = 0;

  while (startIndex < line.length()) {
    if (line.indexOf("&", startIndex) > 0) {
      endIndex = line.indexOf("&", startIndex); //find the end of this value.
    } else {
      endIndex = line.length(); //For the final value we won't find the end based on the &.
    }
    int endKey = line.indexOf("=", startIndex); //end of the key.

    //Test to see if this is the key we are looking for.
    if (line.substring(startIndex, endKey) == key) {
      //this is the key
      return (line.substring(endKey+1,endIndex));
    }
    //Set a new start for the next parameter.
    startIndex = endIndex + 1;
  }
  //We made it all the way through the line without finding the key. Return an empty String.
  return ("");
}

bool StuServer::connectWiFi(bool interactive)
{
  //Are we reverting the wifi info the the saved values?
  if (_wifiRevert) {
    //Revert our wifi info and retry once.
    getAdmin(LittleFS);
    WiFi.disconnect();
    _wifiRevert = false;
  }
  //Test first to see if we have a reconnect flag.
  if (_wifiReconnect) {
    WiFi.disconnect();
    _wifiReconnect = false;
    _wifiRevert = true; //Success below will reset this. Failure will leave it.
  }

  // This may be called while we're connected. If we are, just return true.
  if (WiFi.status() == WL_CONNECTED) return true;
  
  // check for a wifi config file. If one exists, connect the WIFI.
  if ((_ssid == "" || _password == "" || _wifiHasConnected == false) && interactive){
    Serial.println("No values saved for ssid or password, or never successfully connected");
    getWiFi();
  }
  
  // Connect to Wi-Fi
  WiFi.mode(WIFI_STA);
  WiFi.begin(_ssid.c_str(), _password.c_str());
  Serial.print("Connecting to WiFi ..");
  int count=0;
  while (WiFi.status() != WL_CONNECTED) {
    Serial.print('.');
    delay(1000);
    count ++;
    if (count > maxWiFiAttempts) {
      if (interactive && _wifiHasConnected == 0) {
        Serial.println("");
        Serial.println("Connection timeout, re-enter credentials.");
        getWiFi();
        WiFi.disconnect();
        WiFi.begin(_ssid.c_str(), _password.c_str());
        count=0;
        continue;
      } else if (interactive) {
        //On boot we're failing to connect to a previously known-good WIFI.
        Serial.println("Failed to connect on timeout. Incrementing count of failed boots.");
        _wifiConnectAttempts += 1;
        if (_wifiConnectAttempts >= maxWiFiBootFails) {
          _ssid = "";
          _password = "";
          Serial.println("Failed to connect on boot too many times; resetting WIFI info.");
        }

        putAdmin(LittleFS); //Note that this saves the entire file, including ssid/password again.
      }
    return false;
    }
  }
  
  // print the SSID of the network you're attached to:
  Serial.print("SSID: ");
  Serial.println(WiFi.SSID());
  // print your WiFi shield's IP address:
  IPAddress ip = WiFi.localIP();
  Serial.print("IP Address: ");
  Serial.println(ip);
  // print the received signal strength:
  long rssi = WiFi.RSSI();
  Serial.print("signal strength (RSSI):");
  Serial.print(rssi);
  Serial.println(" dBm");

  if (!_wifiHasConnected || _wifiConnectAttempts > 0){
    // This is our first success, or a success after a logged boot failure.
    _wifiHasConnected = true;
    _wifiConnectAttempts = 0;
    Serial.println("Success! Saving Credentials.");
    putAdmin(LittleFS);
  }
  _wifiReconnect = false;
  _wifiRevert = false;
  return true;
}

void StuServer::getWiFi()
{

  //Function to get the wifi credentials.
  Serial.println("Enter the wifi SSID: ");
  while (Serial.available() == 0) {}     //wait for data available
  _ssid = Serial.readString();  //read until timeout
  _ssid.trim();

  Serial.println("Enter the wifi password: ");
  while (Serial.available() == 0) {}     //wait for data available
  _password = Serial.readString();  //read until timeout
  _password.trim();

  Serial.println("Set a password to make configuration changes: ");
  while (Serial.available() == 0) {}     //wait for data available
  _webPass = Serial.readString();  //read until timeout
  _webPass.trim();

  Serial.println("Trying WIFI Credentials");
  Serial.print("SSID: ");
  Serial.print(_ssid);
  Serial.print(" password: ");
  Serial.println(_password);
  Serial.println("Attempting to connect now");
}

void StuServer::getAdmin(fs::FS &fs)
{
  File file = fs.open("/admin.txt");

  if (!file) {
    Serial.println("Could not open admin file for reading.");
  } else {
    uint8_t l=0;
    while (file.available()) {
      char c = file.read();
      if (c == '\n') {
        l++;
        continue;
      }
      switch (l) {
        case 0:
          _ssid += c;
          break;
        case 1:
          _password += c;
          break;
        case 2:
          _wifiHasConnected = c;
          break;
        case 3:
          _wifiConnectAttempts = c; //Note: single character here so can't hold the full range of an unsigned int.
          break;
        case 4:
          _webPass += c;
          break;
      }
    }
    file.close();
  }
}

void StuServer::putAdmin(fs::FS &fs)
{
  File file = fs.open("/admin.txt", FILE_WRITE);

  if (!file) {
    Serial.println("Could not open admin file for writing.");
  } else {
    file.print(_ssid);
    file.print("\n");
    file.print(_password);
    file.print("\n");
    file.write(_wifiHasConnected);
    file.print("\n");
    file.write(_wifiConnectAttempts);
    file.print("\n");
    file.print(_webPass);
    file.print("\n");
    file.close();
  }
}

void StuServer::putAddrStr(File &file, String s)
{
  //Serial.println(s);
  if (s.length()<16) s = "0000000000000000"; //The saved value needs to always be 8 unit8_t's.
  for (uint i=0; i<8; i++) {
    //char num[3] = s.substring(2*i,2*i+1).c_str();
    //file.write(strtol(num, NULL, 16));
    uint8_t n = strtol(s.substring(2*i,2*i+2).c_str(), NULL, 16);
    //Serial.println(s.substring(2*i,2*i+2).c_str());
    //Serial.println(n);
    file.write(n);
  }
  file.write('\n');
}

String StuServer::getAddrString(File &file)
{
  //Note: since \n is character 10, which is in the valid address space, we can't key on that.
  if (!file) return "0000000000000000";

  DeviceAddress a;
  for (uint8_t i = 0; i < 8; i++)
  {
    a[i] = file.read();
  }

  if (file.read() == '\n') {
    return _LED.address2String(a);
  } else {
    return "0000000000000000";
  }
}

