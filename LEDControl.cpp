#include "Arduino.h"
#include "WiFi.h"
#include "FS.h"
#include <LittleFS.h>
#include "LEDControl.h"
#include <SPI.h>
#include <DallasTemperature.h>
#include <Wire.h>

// printf: u - unsigned int
// d or i: signed int
// f: float
// s: string

#define FORMAT_LITTLEFS_IF_FAILED true

#define maxLUT 10  //Note: this value of 10 is basically hard-coded in the server, too. Beware changing this number!
#define maxLUTEntries 10
#define maxChain 10
#define maxAutoLinks 100
#define maxManLinks 20
#define maxTemp 20 //This is double the number that can be functionally used by the system, given the limit of 10LUT.
#define maxLight 3
#define maxTLC5947 10
#define maxTLC59711 10
static const uint16_t maxChan = maxTLC5947 * 24 + maxTLC59711 * 12;

static const uint8_t pVals[] = { 128, 64, 32, 16, 8, 4, 2, 1 };
static const uint16_t lVals[] = { 2048, 1024, 512, 256, 128, 64, 32, 16 };

// Definitions for pins and number of devices.
#define _5947_MISO 19
#define _5947_MOSI 23
#define _5947_SCLK 18
#define _5947_SS 5
#define _59711_MISO 12
#define _59711_MOSI 13
#define _59711_SCLK 14
#define _59711_SS 15



static const uint16_t spiClk = 1000000;  //1 MHz

SPIClass *_5947 = NULL;
SPIClass *_59711 = NULL;
DallasTemperature *_s = NULL;

// Global Variables. This is where we save the config data. Going to take up a bunch of memory... revisit limits to number of we're running out.
//uint8_t nParamEntries = 0;
bool goodChain[maxChain] = {};
bool goodLUT[maxLUT] = {};
uint8_t SV[maxChain] = {};                                      //Value input selections. See below.
int32_t VC[maxChain] = {};                                      //If SV is c: This is the constant value. If SV is l: This is the LUT ID.
uint8_t P1S[maxChain] = {};                                 //Parameter1 Selections: 0 if Constant, 1 if LUT. Use VPI/TPI to know which entry goes with which chain.
int32_t P1V[maxChain] = {};                                 //Parameter1 Values: If P1S is 0: This is the constant value. If P1S is 1: This is the LUT Index.
uint8_t P2S[maxChain] = {};                                 //Parameter2 Selections: 0 if Constant, 1 if LUT. Use VPI/TPI to know which entry goes with which chain.
int32_t P2V[maxChain] = {};                                 //Parameter2 Values: If P1S is 0: This is the constant value. If P1S is 1: This is the LUT Index.
uint8_t P3S[maxChain] = {};                                 //Parameter3 Selections: 0 if Constant, 1 if LUT. Use VPI/TPI to know which entry goes with which chain.
int32_t P3V[maxChain] = {};                                 //Parameter3 Values: If P1S is 0: This is the constant value. If P1S is 1: This is the LUT Index.
uint8_t TF[maxChain] = {};                                      //This is the function ID.
int32_t TD[maxChain][3] = {};  //Delays for the variation function by set number.
uint8_t cLen[maxChain] = {};                                    //Chain length for each chain.
bool isAuto[maxChain] = {};                                     //Are increments auto? (manual = false)
int32_t IM[maxChain][3] = {};                                   //Input multipliers. If SS is 1: the 3rd and 4th entries not used. Value, Time or R Val, G Val, B Val, Time.
int32_t IO[maxChain][3] = {};                                   //Input offsets. Same as multipliers in terms of data format.
uint8_t AS[maxChain] = {};  //Automatic delays selection - 0 for constant, 1 for LUT.
int32_t AD[maxChain] = {};                                   //Automatic Delay value - if constant, the value of the constant, if LUT, the ID of the LUT.
uint8_t chanSel[maxChain][maxAutoLinks][maxChan / 8 + 1] = {};  //Channel selection data. Held in memory as the same packed bools as in the data files and determined on the fly.
int32_t MM[maxChain][maxManLinks][3] = {};                      //Manual multipliers. Use a counter to enter these is order and then upon processing make sure the read them out in the same order. Not using any sort of a variable to keep track of mappings.
int32_t MO[maxChain][maxManLinks][3] = {};                      //Manual offsets. Same as multipliers in terms of data format.
int32_t MD[maxChain][maxManLinks][3] = {};                      //Manual offsets. Same as multipliers in terms of data format.

//Note: for the L things, need to take the LUTnumber-1, but in saving the calculated values, need to save the "unselected" value to index 0 and the calulated values to indexes 1 to numLUT.
uint8_t LI[maxLUT] = {};          //LUT Inputs types (see LUTInputIDs) 0=N/A or not selected. Also used for bad inputs on any of the other categories, 1=Temp, 2=Light, 3=DDP
uint8_t LIV[maxLUT] = {};         //Value for the input type. If temp: index of the associated tempID, if light: index of the light sensor (0 to 2), if DDP channel: index of the DDP channel selection.
// Don't need to save light sensor IDs, we will access by index. DDP channels also access by ID.
uint8_t LN[maxLUT] = {};
int32_t LV[maxLUT][maxLUTEntries][4] = {};  //LUT Table, LUT row, 4 columns (input, out1, out2, out3).


int32_t chanVals[maxChan] = {};
int32_t inVal[3] = {};
int32_t dlyVal[3] = {};
int32_t LUTVals[maxLUT][3] = {};
bool goodTemp[maxTemp] = {};
DeviceAddress tempID[maxTemp] = {};  //Saved temp IDs from the user input. This way we can handle temp sensors coming/going and the order changing gracefully.
int32_t tempVals[maxTemp] = {};       //Maybe don't even use? Read the temp and directly perform the LUT.
uint8_t DDPVals[maxChan] = {};
uint8_t _SSz = 1;


// *************The Code*******************
LEDControl::LEDControl() {
  uint8_t _outCfg = 0;
  uint8_t _nChain = 0;
  uint8_t _nLUT = 0;
  uint16_t _nChan = 0;
  uint8_t _lightGain = 1;
  uint16_t _lightVals[2] = {};
  uint8_t _tempUnits = 0;

  _5947 = new SPIClass(VSPI);
  _59711 = new SPIClass(HSPI);

  //Set some variables.
  _maxManLinks = maxManLinks;
  _maxAutoLinks = maxAutoLinks;
  _maxTLC5947 = maxTLC5947;
  _maxTLC59711 = maxTLC59711;
  _maxChain = maxChain;
  _maxLUT = maxLUT;
  _maxLUTEntries = maxLUTEntries;
  _maxChan = maxTLC5947 * 24 + maxTLC59711 * 12;
  _maxTemp = maxTemp;

  //Setup the SPIs.
  _5947->begin(_5947_SCLK, _5947_MISO, _5947_MOSI, _5947_SS);
  _59711->begin(_59711_SCLK, _59711_MISO, _59711_MOSI, _59711_SS);

  pinMode(_5947_SS, OUTPUT);
  pinMode(_59711_SS, OUTPUT);
}

void LEDControl::begin() {
  if (!LittleFS.begin(FORMAT_LITTLEFS_IF_FAILED)) {
    Serial.println("LittleFS Mount Failed");
    return;
  }

  getSetup(LittleFS);
  getConfig(LittleFS);
  getLUT(LittleFS);
}

void LEDControl::getSetup(fs::FS &fs) {
  File file = fs.open("/setup.txt");

  if (!file) {
    Serial.println("Could not open setup file for reading.");
  } else {
    uint8_t l = 0;
    while (file.available()) {
      uint8_t c = file.read();
      switch (l) {
        case 0:
          _lightGain = c;
          break;
        case 1:
          _tempUnits = c;
          break;
        case 2:
          _5947NUM = c;
          break;
        case 3:
          _59711NUM = c;
          break;
        case 4:
          _nChain = c;
          break;
        case 5:
          _nLUT = c;
          break;
        case 6:
          _outCfg = c;
          break;
      }
      l++;
    }
    file.close();

    _nChan = _5947NUM * 24 + _59711NUM * 12;
    if (!_outCfg) {
      _SSz = 3;
    } else {
      _SSz = 1;
    }

    //Set the gain configuration of the light sensor.
    //Wire.beginTransmission(0x29);
    //Wire.write(0xA0);
    //Wire.write(0x03);
    //Wire.endTransmission();
    Wire.beginTransmission(0x29);
    Wire.write(0xA1);
    Wire.write(0x80); //System Reset
    Wire.endTransmission();
    Wire.beginTransmission(0x29);
    Wire.write(0xA1);
    switch (_lightGain) {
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
  }
}

void LEDControl::getConfig(fs::FS &fs) {
  //Cycle through each chain.
  for (uint8_t c = 0; c < _nChain; c++) {
    uint8_t thisNum = c + 1;
    String chainNum = (String)thisNum;  //Chain files numbered 1 through 10.
    String thisCfgFile = "/config" + chainNum + ".txt";
    File file = fs.open(thisCfgFile);
    Serial.printf("Opening file: %s\n", thisCfgFile);

    if (!file) {
      goodChain[c] = false;
      continue;  //If we couldn't open the file, just skip to the next one.
    }
    Serial.println("File open success!");
    goodChain[c] = true;

    //First line: SV.
    uint8_t sv = file.read();
    file.read();  //The first newline
    Serial.printf("sv: %u\n", sv);

    switch (sv) {
      case 'c':  //99
        {
          SV[c] = 0;
          file.read((uint8_t *)&VC[c], 4);
          for (uint8_t i = 0; i < 3; i++) file.read();
          Serial.printf("VC[%u]: %i\n", c, VC[c]);
          break;
        }
      case 'l':  //108
        {
          SV[c] = 1;
          for (uint8_t i = 0; i < 5; i++) file.read();
          VC[c] = file.read();  //This is the lut id. I think this will work?
          Serial.printf("VC[%u]: %i\n", c, VC[c]);
          file.read();  //newline after the LUT id.
          break;
        }
      default:  //User either didn't pick anything '0' or we have some invalid value.
        {
          SV[c] = 0;
          VC[c] = 0;
          for (uint8_t i = 0; i < 7; i++) file.read();
          break;
        }
    }

    //Input offsets/multipliers. We always get 6 values regardless of set size.
    for (uint8_t i = 0; i < 3; i++) {
      file.read((uint8_t *)&IO[c][i], 4); //Offset
      file.read((uint8_t *)&IM[c][i], 4); //Multiplier
      Serial.printf("IO[%u][%u]: %i\n", c, i, IO[c][i]);
      Serial.printf("IM[%u][%u]: %i\n", c, i, IM[c][i]);
    }
    file.read();  //Newline after the Inputs.

    TF[c] = file.read();  //This is the function id. I think this will work?
    Serial.printf("TF[%u]: %i\n", c, TF[c]);
    file.read();  //newline after the function id.

    P1S[c] = file.read();  //Parameter 1 Selection.
    Serial.printf("P1S[%u]: %i\n", c, P1S[c]);
    file.read();  //newline after P1S
    switch (P1S[c]) {
      case 'c':  //99
        {
          file.read((uint8_t *)&P1V[c], 4);
          Serial.printf("P1V[%u]: %i\n", c, P1V[c]);
          for (uint8_t i = 0; i < 3; i++) file.read();
          break;
        }
      case 'l':  //108
        {
          for (uint8_t i = 0; i < 5; i++) file.read();
          P1V[c] = file.read();
          Serial.printf("P1V[%u]: %i\n", c, P1V[c]);
          file.read();
          break;
        }
      default:
        {
          for (uint8_t i = 0; i < 7; i++) file.read();
          P1S[c] = 'c';
          P1V[c] = 0;
          Serial.printf("P1V[%u]: %i\n", c, P1V[c]);
          break;
        }
    }

    P2S[c] = file.read();  //Parameter 2 Selection.
    Serial.printf("P2S[%u]: %i\n", c, P2S[c]);
    file.read();  //newline after P2S
    switch (P2S[c]) {
      case 'c':  //99
      {
        file.read((uint8_t *)&P2V[c], 4);
        Serial.printf("P2V[%u]: %i\n", c, P2V[c]);
        for (uint8_t i = 0; i < 3; i++) file.read();
        break;
      }
      case 'l':  //108
      {
        for (uint8_t i = 0; i < 5; i++) file.read();
        P2V[c] = file.read();
        Serial.printf("P2V[%u]: %i\n", c, P2V[c]);
        file.read();
        break;
      }
      default:
      {
        for (uint8_t i = 0; i < 7; i++) file.read();
        P2S[c] = 'c';
        P2V[c] = 0;
        Serial.printf("P2V[%u]: %i\n", c, P2V[c]);
        break;
      }
    }

    P3S[c] = file.read();  //Parameter 3 Selection.
    Serial.printf("P3S[%u]: %i\n", c, P3S[c]);
    file.read();  //newline after P3S
    switch (P3S[c]) {
      case 'c':  //99
      {
        file.read((uint8_t *)&P3V[c], 4);
        Serial.printf("P3V[%u]: %i\n", c, P3V[c]);
        for (uint8_t i = 0; i < 3; i++) file.read();
        break;
      }
      case 'l':  //108
      {
        for (uint8_t i = 0; i < 5; i++) file.read();
        P3V[c] = file.read();
        Serial.printf("P3V[%u]: %i\n", c, P3V[c]);
        file.read();
        break;
      }
      default:
      {
        for (uint8_t i = 0; i < 7; i++) file.read();
        P3S[c] = 'c';
        P3V[c] = 0;
        Serial.printf("P3V[%u]: %i\n", c, P3V[c]);
        break;
      }
    }

    //Delay values for the sets.
    for (uint8_t i = 0; i < 3; i++) {
      file.read((uint8_t *)&TD[c][i], 4);
      Serial.printf("TD[%u][%u]: %i\n", c, i, TD[c][i]);
    }
    file.read();  //Newline after the Delays.

    //Up to the number of chain elements.
    cLen[c] = file.read();
    Serial.printf("cLen[%u]: %i\n", c, cLen[c]);
    file.read();  //Newline after number of chain elements.

    //Automatic/Manual selection.
    uint8_t am = file.read();
    if (am == 'A') {
      isAuto[c] = true;
    } else {
      isAuto[c] = false;
    }
    Serial.printf("isAuto[%u]: %d\n", c, isAuto[c]);
    file.read();  //Newline for auto/manual.

    //Selection for auto delays.
    uint8_t as = file.read();
    file.read();  //The first newline
    Serial.printf("as: %u\n", as);

    switch (as) {
      case 'c':  //99
      {
        AS[c] = 0;
        file.read((uint8_t *)&AD[c], 4);
        for (uint8_t i = 0; i < 3; i++) file.read();
        Serial.printf("AD[%u]: %i\n", c, AD[c]);
        break;
      }
      case 'l':  //108
      {
        AS[c] = 1;
        for (uint8_t i = 0; i < 5; i++) file.read();
        AD[c] = file.read();  //This is the lut id. I think this will work?
        Serial.printf("AD[%u]: %i\n", c, AD[c]);
        file.read();  //newline after the LUT id.
        break;
      }
      default:  //User either didn't pick anything '0' or we have some invalid value.
      {
        AS[c] = 0;
        AD[c] = 0;
        for (uint8_t i = 0; i < 7; i++) file.read();
        break;
      }
    }

    //Channel selection data.
    uint8_t divTest = _nChan % 8;
    uint8_t nRead;
    if (divTest == 0) {
      nRead = _nChan / 8;
    } else {
      nRead = (_nChan / 8) + 1;
    }
    for (uint8_t j = 0; j < cLen[c]; j++) {
      Serial.printf("Channel Selection for link %u: ", j);
      for (uint8_t i = 0; i < nRead; i++) {
        chanSel[c][j][i] = file.read();
        uint8_t thisSet = chanSel[c][j][i];
        for (uint8_t ch = 0; ch < 8; ch++) {
          uint8_t thisSel = thisSet / pVals[ch];
          Serial.print(thisSel);
          thisSet = thisSet % pVals[ch];
        }
      }
      Serial.println("");
      file.read();  //Newline after each link selections.
    }

    //Manual offsets/multiplier/delay data.
    if (!isAuto[c]) {
      for (uint8_t j = 0; j < cLen[c]; j++) {
        for (uint8_t i = 0; i < 3; i++) {
          file.read((uint8_t *)&MO[c][j][i], 4); //Offset
          file.read((uint8_t *)&MM[c][j][i], 4); //Multiplier
          file.read((uint8_t *)&MD[c][j][i], 4); //Delay
          Serial.printf("MO[%u][%u][%u]: %i\n", c, j, i, MO[c][j][i]);
          Serial.printf("MM[%u][%u][%u]: %i\n", c, j, i, MM[c][j][i]);
          Serial.printf("MD[%u][%u][%u]: %i\n", c, j, i, MD[c][j][i]);
        }
        file.read();  //newline after each link.
      }
    }
    file.close();
  }
}

void LEDControl::getLUT(fs::FS &fs) {
  //Cycle through each LUT.
  uint8_t tempCtr = 0;
  for (uint8_t l = 0; l < _nLUT; l++) {
    uint8_t thisNum = l + 1;
    String LUTNum = (String)thisNum;  //LUT files numbered 1 through 10.
    String thisLUTFile = "/LUT" + LUTNum + ".txt";
    File file = fs.open(thisLUTFile);
    Serial.printf("Opening file: %s\n", thisLUTFile);

    if (!file) {
      goodLUT[l] = false;
      continue;  //If we couldn't open the file, just skip to the next one.
    }
    Serial.println("File open success!");
    goodLUT[l] = true;

    //First line: Input ID.
    uint8_t li = file.read();
    file.read();  //The first newline
    Serial.printf("li: %u\n", li);
    DeviceAddress tempT;
    bool nonZeros = false;

    switch (li) {
      case 'T':  //84
      {
        for (uint8_t i = 0; i < 8; i++) {
          //Modified the witing so it's always 8 uint8_t's.
          tempT[i] = file.read();
          if (tempT[i] != 0) nonZeros = true;
        }

        goodTemp[l] = nonZeros;
        file.read();  //Read out the trailing newline after the id.

        if (!nonZeros) {
          //This was a all-zero ID and don't use it.
          LI[l] = 0;
          break;
        }

        LI[l] = 1;
        //Now, need to determine if any of our existing tempIDs already are a match, and if so, use that.
        bool foundMatch = false;
        for (uint8_t i = 0; i < maxTemp; i++) {
          bool isMatch = true;
          for (uint8_t j = 0; j < 8; j++) {
            if (tempT[j] != tempID[i][j]) {
              isMatch = false;
              break;
            }
          }
          if (isMatch) {
          //if (tempT == tempID[i]) {  //I think I have to compare element by element.
            foundMatch = true;
            LIV[l] = i;
            break;
          }
        }
        if (!foundMatch) {
          //Need to save and use a new tempID.
          for (uint8_t j = 0; j < 8; j++) {
            tempID[tempCtr][j] = tempT[j];
          }
          LIV[l] = tempCtr;
          tempCtr++;
        }
        for (uint8_t i = 0; i < 4; i++) file.read();  //Read out the 4 bytes for the L and D entries.
        break;
      }
      case 'L':  //76
        for (uint8_t i = 0; i < 9; i++) file.read(); //8 byte address + trailing newline.
        LI[l] = 2;
        LIV[l] = file.read();
        for (uint8_t i = 0; i < 3; i++) file.read();  //trailing newline + D entry.
        if (LIV[l] == 0) {
          //No selection was made.
          LI[l] = 0;
        } else {
          LIV[l] -= 1; //Need to subtract 1 to get to the actual one we want.
        }
        Serial.printf("LI[%u]: %i\n", l, LI[l]);
        Serial.printf("LIV[%u]: %i\n", l, LIV[l]);
        break;
      case 'D':  //68
        for (uint8_t i = 0; i < 9; i++) file.read(); //8 byte address + trailing newline.
        LI[l] = 3;
        for (uint8_t i = 0; i < 2; i++) file.read();  //read past the Light entry
        LIV[l] = file.read(); //The "0" is the "select a value" and R1 is id 1, so just need to subtract 0
        file.read();  //The trailing newline.
        if (LIV[l] == 0) {
          //No selection was made.
          LI[l] = 0;
        } else {
          LIV[l] -= 1; //Need to subtract 1 to get to the actual one we want.
        }
        Serial.printf("LI[%u]: %i\n", l, LI[l]);
        Serial.printf("LIV[%u]: %i\n", l, LIV[l]);
        break;
      default:
        LI[l] = 0;
        LIV[l] = 0;
        for (uint8_t i = 0; i < 13; i++) file.read(); //8 byte address, L, D.
        Serial.printf("LI[%u]: %i\n", l, LI[l]);
        Serial.printf("LIV[%u]: %i\n", l, LIV[l]);
        break;
    }

    //Now we are up to the number of table rows.
    LN[l] = file.read();
    file.read();  //Trailing newline.
    Serial.printf("LN[%u]: %i\n", l, LN[l]);

    //Table entries.
    for (uint8_t i = 0; i < LN[l]; i++) {
      for (uint8_t j = 0; j < 4; j++) {
        file.read((uint8_t *)&LV[l][i][j], 4);
      }
      file.read();  //newline between table rows.
    }
    //I think all done.
    file.close();

    //Sort the LUT table, so later we can assume it's sorted. Ascending by input.
    for (uint8_t i = 0; i < LN[l] - 1; i++) {
      uint8_t min = i;
      for (uint8_t j = i + 1; j < LN[l]; j++) {
        if (LV[l][j][0] < LV[l][min][0]) min = j;
      }
      if (min != i) {
        int32_t temp[4] = {};
        temp[0] = LV[l][min][0];
        temp[1] = LV[l][min][1];
        temp[2] = LV[l][min][2];
        temp[3] = LV[l][min][3];
        LV[l][min][0] = LV[l][i][0];
        LV[l][min][1] = LV[l][i][1];
        LV[l][min][2] = LV[l][i][2];
        LV[l][min][3] = LV[l][i][3];
        LV[l][i][0] = temp[0];
        LV[l][i][1] = temp[1];
        LV[l][i][2] = temp[2];
        LV[l][i][3] = temp[3];
      }
    }
    Serial.printf("Post-sort LUT %u\n", l);
    for (uint8_t i = 0; i < LN[l]; i++) {
        Serial.printf("%i, %i, %i, %i\n", LV[l][i][0], LV[l][i][1], LV[l][i][2], LV[l][i][3]);
    }
  }


  //Set all the LUT values to zeros, so when calculating later we can just ignore the ones flagged bad without worrying about if they are set to garbage.
  for (uint8_t i = 0; i < maxLUT + 1; i++) {
    for (uint8_t j = 0; j < 3; j++) {
      LUTVals[i][j] = 0;
    }
  }
}

void LEDControl::setLED() {
  //Main logic for setting the LEDs.
  //Check to see if we're set for DDP direct.

  if (_outCfg == 2) {
    //Direct DDP.
    for (uint16_t i = 0; i < _nChan; i++) {
    chanVals[i] = DDPVals[i] * 1000;
    }
  } else {
    //Need to calc and populate the channel data.
    //Note: this depends on your separately running setLUT every once in a while to keep the input data fresh. Doesn't automatically do it here so you can control how often each runs.
    //Zero out the channels.
    for (uint16_t i = 0; i < _nChan; i++) chanVals[i] = 0;

    const uint32_t thisTime = millis();  //Use a unified time across all calculations.

    //Loop through each config, setting channel values as we go.
    for (uint8_t c = 0; c < _nChain; c++) {
      if (!goodChain[c]) continue;  //If we didn't flag this chain as good, don't use any of it's data.

      //Find the input value for this chain.
      switch (SV[c]) {
        case 0:
          //Constant.
          inVal[0] = VC[c] * IM[c][0] / 1000;
          inVal[1] = VC[c] * IM[c][1] / 1000;
          inVal[2] = VC[c] * IM[c][2] / 1000;
          break;
        case 1:
          //LUT.
          //Note: Here's where we accound for the selections being 1->numLut rather than 0-?numLut-1
          inVal[0] = LUTVals[VC[c]-1][0] * IM[c][0] / 1000;
          inVal[1] = LUTVals[VC[c]-1][1] * IM[c][1] / 1000;
          inVal[2] = LUTVals[VC[c]-1][2] * IM[c][2] / 1000;
          break;
      }

      //Serial.printf("inVal: %i, %i, %i\n", inVal[0], inVal[1], inVal[2]);

      //Cycle through each link, modifying channel values as we go.
      for (uint8_t l = 0; l < cLen[c]; l++) {
        //Setup the delay for this link.
        if (isAuto[c]) {
          switch (AS[c]) {
            case 0:
              //Constant.
              dlyVal[0] = TD[c][0] + l*AD[c];
              dlyVal[1] = TD[c][1] + l*AD[c];
              dlyVal[2] = TD[c][2] + l*AD[c];
              break;
            case 1:
              //LUT.
              dlyVal[0] = TD[c][0] + l*LUTVals[AD[c]-1][0];
              dlyVal[1] = TD[c][1] + l*LUTVals[AD[c]-1][0];
              dlyVal[2] = TD[c][2] + l*LUTVals[AD[c]-1][0];
              break;
          }
        } else {
          dlyVal[0] = TD[c][0] + MD[c][l][0];
          dlyVal[1] = TD[c][1] + MD[c][l][1];
          dlyVal[2] = TD[c][2] + MD[c][l][2];
        }

        //Serial.printf("dlyVal: %i, %i, %i\n", dlyVal[0], dlyVal[1], dlyVal[2]);
        uint8_t setCtr = 0;
        uint8_t packCtr = 0;
        uint8_t packIdx = 0;
        uint8_t thisPack = chanSel[c][l][packCtr];

        for (uint16_t ch = 0; ch < _nChan; ch++) {
          //Decide if this channel is selected for this link.
          uint8_t thisSel = thisPack / pVals[packIdx];
          thisPack = thisPack % pVals[packIdx];
          packIdx++;
          if (packIdx >= 8) {
            //Need another pack and adjust the counters.
            packCtr++;
            packIdx = 0;
            thisPack = chanSel[c][l][packCtr];
          }

          if (thisSel) {
            //Serial.printf("chan %u selected with inval %i and delay %i\n", ch, inVal[setCtr], dlyVal[setCtr]);
            int32_t v = inVal[setCtr] * getFunct(thisTime-dlyVal[setCtr], c, setCtr)/4095; //All functions output a value between 0 and 4095, and we want the function to act like a scale from 0 to 100%
            if (!isAuto[c]) {
              chanVals[ch] += v * MM[c][l][setCtr] / 1000 + MO[c][l][setCtr] + IO[c][setCtr];
            } else {
              chanVals[ch] += v + IO[c][setCtr];
            }
          }

          setCtr++;
          if (setCtr >= _SSz) setCtr = 0;
        }
      }
    }
  }
  //All of the channel values are set.

  /*
  //Temporary (??) output the channel values to Serial.
  Serial.println("Channel values:");
  for (uint16_t ch=0; ch<_nChan; ch++) {
    Serial.print(chanVals[ch]);
    Serial.print(", ");
  }
  Serial.println("");
  */

  //Now, send our channel values out to hardware.
  //First, the 5947's
  //TODO: Untested code since we don't have a 5947 handy. The trickiest part is coverting our x1klong to a 12 bit number as we transfer 8 bits at a time.
  if (_5947NUM > 0) {
    uint8_t data[36] = {};
    uint8_t dataCtr = 0;
    uint8_t bCtr = 0;
    uint8_t b = 0;
    for (uint16_t i = 0; i < _5947NUM * 24; i++) {
      int32_t thisVal = chanVals[i] * 16 / 1000;
      if (bCtr) {
        //Second half of a pair.
        if (thisVal > 4095) {
          b += 15;
          data[dataCtr] = b;
          dataCtr++;
          b = 255;
          data[dataCtr] = b;
          dataCtr++;
        } else {
          if (thisVal < 0) {
            data[dataCtr] = b;
            dataCtr++;
            b = 0;
            data[dataCtr] = b;
            dataCtr++;
          } else {
            //Find the MSB4 bits of thisVal and add LSB4 bits to b.
            for (uint8_t j = 0; j < 4; j++) {
              b += pVals[j + 4] * thisVal / lVals[j];
              thisVal = thisVal % lVals[j];
            }
            data[dataCtr] = b;
            dataCtr++;
            //Value should be down to the range of uint8_t.
            b = thisVal;
            data[dataCtr] = b;
            dataCtr++;
          }
        }
        bCtr = 0;
      } else {
        //First half of a pair.
        if (thisVal > 4095) {
          b = 255;
          data[dataCtr] = b;
          dataCtr++;
          b = 240;
        } else {
          if (thisVal < 0) {
            b = 0;
            data[dataCtr] = b;
            dataCtr++;
            //b needs to stay at zero.
          } else {
            b = 0;  //Reset the value of b.
            //Find our first 8 bits, bit by bit.
            for (uint8_t j = 0; j < 8; j++) {
              b += pVals[j] * thisVal / lVals[j];
              thisVal = thisVal % lVals[j];
            }
            data[dataCtr] = b;
            dataCtr++;
            b = 0;
            //Now, need to upconvert the last 4 bits.
            for (uint8_t j = 0; j < 4; j++) {
              b += pVals[j] * thisVal / pVals[j + 4];
              thisVal = thisVal % pVals[j + 4];
            }
          }
        }
        bCtr = 1;
      }
      if (dataCtr >= 36) {
        //We have one device's worth of data buffered.
        noInterrupts();
        _5947->beginTransaction(SPISettings(spiClk, MSBFIRST, SPI_MODE0));
        digitalWrite(_5947_SS, LOW);
        _5947->transfer(data, 36);
        digitalWrite(_5947_SS, HIGH);
        _5947->endTransaction();
        interrupts();
        delay(1);
        dataCtr = 0;
      }
    }
  }

  if (_59711NUM > 0) {
    uint8_t data[28] = {};
    uint8_t dataCtr = 0;

    for (uint16_t i = _5947NUM * 24; i < _nChan; i++) {
      if (!dataCtr) {
        //Need to output a header.
        data[dataCtr] = 0x96;  //100101 (magic code) + 1 (outtmg rsng edge) + 0 (extgck false)
        dataCtr++;
        data[dataCtr] = 0xDF;  //1 (TMGRST en) 1 (DSPRPT en) 0 (BLANK dis) 11111 (BCB)
        dataCtr++;
        data[dataCtr] = 0xFF;  //11111111 (BCB and BCG)
        dataCtr++;
        data[dataCtr] = 0xFF;  //11111111 (BCG and BCR)
        dataCtr++;
      }
      int32_t thisVal = chanVals[i] * 256 / 1000;
      if (thisVal > 65535) thisVal = 65535;
      if (thisVal < 0) thisVal = 0;
      uint8_t b = thisVal / 256;
      memcpy(&data[dataCtr], &b, 1);
      dataCtr++;
      b = thisVal % 256;
      memcpy(&data[dataCtr], &b, 1);
      dataCtr++;

      if (dataCtr >= 28) {
        //We have one device's worth of data buffered.
        noInterrupts();
        _59711->beginTransaction(SPISettings(spiClk, MSBFIRST, SPI_MODE0));
        digitalWrite(_59711_SS, LOW);
        _59711->transfer(data, 28);
        digitalWrite(_59711_SS, HIGH);
        _59711->endTransaction();
        interrupts();
        delay(1);
        dataCtr = 0;
      }
    }
  }
}

void LEDControl::calcLUT() {
  for (uint8_t l = 0; l < _nLUT; l++) {
    uint8_t ln = LN[l]-1;
    int32_t inVal = 0;
    switch (LI[l]) {
      case 1:
      {
        //Temp
        inVal = (int32_t) getTemp(LIV[l])*1000;  //do the 1kfloat conversion.
        break;
      }
      case 2:
      {
        //Light
        switch (LIV[l]) {
          case 1:
            //IR
            inVal = _lightVals[1]*1000; //TODO: Is the *1k a good idea?
            break;
          case 2:
            //Fullspectrum
            inVal = _lightVals[0]*1000;
            break;
          default:
            //Visible. This is also the 0 option.
            inVal = (_lightVals[0]-_lightVals[1])*1000;
            break;
        }
        break;
      }
      case 3:
        //DDP Channel.
        inVal = DDPVals[LIV[l]] * 1000;
        break;
    }  //Don't really need a default since we seeded the input as a 0.
    //We now have our raw input value. Now, do the lookup.
    //Test if the the input is less than the smallest table value.
    if (inVal <= LV[l][0][0]) {
      //Output the first entry.
      LUTVals[l][0] = LV[l][0][1];
      LUTVals[l][1] = LV[l][0][2];
      LUTVals[l][2] = LV[l][0][3];
      continue;
    }
    if (inVal >= LV[l][ln][0]) {
      //Output the last entry.
      LUTVals[l][0] = LV[l][ln][1];
      LUTVals[l][1] = LV[l][ln][2];
      LUTVals[l][2] = LV[l][ln][3];
      continue;
    }
    //We're somewhere between the smallest and largest LUT entries.
    for (uint8_t i = 0; i < ln; i++) {
      if (inVal == LV[l][i+1][0]) {
        LUTVals[l][0] = LV[l][i+1][1];
        LUTVals[l][1] = LV[l][i+1][2];
        LUTVals[l][2] = LV[l][i+1][3];
        break;
      }
      if (LV[l][i][0] < inVal && LV[l][i+1][0] > inVal) {  //Based on the previous logic, I think this is guaranteed to always hit.
        int32_t dem = (LV[l][i+1][0] - LV[l][i][0]);
        for (uint8_t j=1;j<4;j++) {
          if (LV[l][i+1][j] == LV[l][i][j]) {
            LUTVals[l][j-1] = LV[l][i][j];
          } else {
            int32_t num = (LV[l][i+1][j] - LV[l][i][j]);
            float slope = (float) num/dem;
            LUTVals[l][j-1] = LV[l][i][j]+(inVal-LV[l][i][0])*slope;
          }
        }
        break;
      }
    }
  }
}

int32_t LEDControl::getFunct(uint32_t time, uint8_t c, uint8_t s) {
  int32_t P1;
  int32_t P2;
  int32_t P3;
  if (P1S[c] == 'c') {
    //Constant
    P1 = P1V[c];
  } else {
    //LUT
    P1 = LUTVals[P1V[c]-1][0];
  }
  if (P2S[c] == 'c') {
    //Constant
    P2 = P2V[c];
  } else {
    //LUT
    P2 = LUTVals[P2V[c]-1][0];
  }
  if (P3S[c] == 'c') {
    //Constant
    P3 = P3V[c];
  } else {
    //LUT
    P3 = LUTVals[P3V[c]-1][0];
  }

  //Serial.printf("P1: %i, P2: %i, P3: %i\n", P1, P2, P3);

  switch (TF[c]) {
    case 't':
      return calcTriangle(P1, P2, P3, time);
      break;
    case 's':
      return calcSquare(P1, P2, P3, time);
      break;
    case 'q':
      return calcQuad(P1, P2, P3, time);
      break;
    case 'g':
      return calcCos(P1, P2, P3, time);
      break;
    default:
      return 4095;
      break;
  }
}

int32_t LEDControl::calcTriangle(int32_t P1, int32_t P2, int32_t P3, uint32_t time) {
  //P1: Duration
  //P2: Period
  //P3: Peak % Duration
  //Outputs a value between 0 and 4095. (12 bits of precision to match the TLC5947)
  //Serial.printf("Triangle P1: %i\n", P1);
  //Serial.printf("Triangle P2: %i\n", P2);
  //Serial.printf("Triangle P3: %i\n", P3);

  //Catch bad values.
  if (P1 <= 0 || P2 <= 0) return 0;

  //First, find where we are in the period.
  uint32_t t = time % P2;

  if (t >= P1) return 0; //We're beyond the duration.

  //Second, find where the peak should be.
  //Confine P3 to 0<=val<=100.
  if (P3 < 0) P3 = 0;
  if (P3 > 99000) P3 = 99000; //Only let's you get up to 99%, but 100% results in a div/0 below.

  uint32_t p = P1 * P3 / 100000;
  //Serial.printf("Triangle p: %u\n", p);
  //Serial.printf("Triangle t: %u\n", t);
  //float FEval = P1 - p;
  //FEval = -4095 / FEval;
  //Serial.printf("Triangle FEval: %i\n", FEval);

  //Now, calc our value based on t.
  
  if (t > p) {
    //On the falling edge of the triangle. Since period does not have to equal duration, need to catch cases where the interpolations goes into the negative and return 0 in those cases.
    //float v = 4095+(t - p)*FEval;
    //return (int32_t)v;

    //Alternate way of calculating it.
    int32_t v = (t-p)*4095;
    v = v / (P1-p);
    return 4095-v;

  } else {
    //On the rising edge of the triangle.
    int32_t v = t * 4095;
    return v / p;
  }
}

int32_t LEDControl::calcSquare(int32_t P1, int32_t P2, int32_t P3, uint32_t time) {
  //P1: Duration
  //P2: Period
  //P3: N/A
  //Outputs a value between 0 and 4095.
  //Catch invalid values.
  if (P1 <= 0 || P2 <= 0) return 0;

  //First, find where we are in the period.
  uint32_t t = time % P2;

  //Now, calc our value based on t.
  if (t > P1) {
    //After the duration, so in the off period.
    return 0;
  } else {
    //Within the duration, so return maxval.
    return 4095;
  }
}

int32_t LEDControl::calcQuad(int32_t P1, int32_t P2, int32_t P3, uint32_t time) {
  //P1: Duration
  //P2: Period
  //P3: N/A
  //Outputs a value between 0 and 4095.
  //Seems like a lot of effort for something that's not all that different from the triangle; but okay.
  if (P1 <= 0 || P2 <= 0) return 0;

  //First, find where we are in the period.
  uint32_t t = time % P2;

  //Now, calc our value based on t.
  if (t > P1) {
    //After the duration, so in the off period.
    return 0;
  } else {
    //Within the duration, so return calc of the quadratic.
    //Note: I'm not sure if we're constrained to these values
    int32_t t1 = 16380 - 16380 * t / P1;
    int32_t v = t1 * t / P1;

    if (v < 0) {
      return 0;
    } else {
      return v;
    }
  }
}

int32_t LEDControl::calcCos(int32_t P1, int32_t P2, int32_t P3, uint32_t time) {
  //P1: Width
  //P2: Period
  //P3: Shape
  //Outputs a value 0 to 4095.
  //Repurposed to gaussian rather than cos, because that would be more interesting.
  if (P1 <= 0 || P2 <= 0) return 0;
  if (P3 <= 0) P3 = 1000;  //Kinda an arbitrary number here.

  //First, find where we are in the period.
  uint32_t t = time % P2;

  if (t <= 0 || t >= P1) {
    //Outside of the width, return a 0.
    return 0;
  }

  int32_t tm = 2000 * t / P1 - 1000;  //ranges from -1000 to 1000
  int32_t v = 4095 * exp(-tm * tm / P3);
  //Serial.printf("V: %i, P1: %i, P2: %i, P3: %i, t: %u\n", v, P1, P2, P3, t);
  return v;
}

void LEDControl::setDDPVal(uint16_t idx, uint8_t val) {
  if (idx < maxChan) DDPVals[idx] = val;
}

void LEDControl::printStatus(WiFiClient client) {
  //Note: The caller needs to set up all of the header, footer, and call this within a <div>. This just prints out a bunch of lines of status.
  client.println("<h3>Sensor Values:</h3>");
  client.println("<ul>");
  client.printf("<li>Light Sensor Visible: %u, Full Spectrum: %u, IR: %u</li>\n", _lightVals[0]-_lightVals[1], _lightVals[0], _lightVals[1]);
  for (uint8_t i=0;i<_maxTemp;i++) {
    if (goodTemp[i]) {
      client.printf("<li>Temperature Sensor: %s: %f</li>\n", address2String(tempID[i]).c_str(), getTemp(i)); //Does it need a c_Str?
    }
  }
  client.println("</ul>");
  client.println("<h3>Look Up Table Values:</h3>");
  client.println("<ul>");
  for (uint8_t i=0;i<_nLUT;i++) {
    client.printf("<li>LUT%u: %f, %f, %f</li>\n", i+1, (float)LUTVals[i][0]/1000, (float)LUTVals[i][1]/1000, (float)LUTVals[i][2]/1000);
  }
  client.println("</ul>");
  client.println("<h3>Channel Values:</h3>");
  client.println("<ul>");
  for (uint16_t i=0;i<_nChan/_SSz;i++) {
    if (_SSz == 1) {
      client.printf("<li>Channel%u: %f</li>\n", i, (float)chanVals[i]/1000);
    } else {
      client.printf("<li>RGB%u: %f, %f, %f</li>\n", i, (float)chanVals[i*3]/1000, (float)chanVals[(i*3)+1]/1000, (float)chanVals[(i*3)+2]/1000);
    }
  }
  client.println("</ul>");
}

void LEDControl::setLight(uint8_t c[]) {
  _lightVals[0] = uint16_t(c[1]) << 8 | uint16_t(c[0]);
  _lightVals[1] = uint16_t(c[3]) << 8 | uint16_t(c[2]);
}

void LEDControl::setTemp(DallasTemperature s) {
  _s=&s;
}

String LEDControl::address2String(DeviceAddress a)
{
  char thisAddr[17] = "";
  for (uint8_t i = 0; i < 8; i++)
  {
    char c[3];
    sprintf(c, "%X", a[i]);
    //Serial.println(c);
    
    if (a[i] < 16) {
      thisAddr[2*(i)] = '0';
      thisAddr[2*(i)+1] = c[0];
    } else {
      thisAddr[2*(i)] = c[0];
      thisAddr[2*(i)+1] = c[1];
    }
  }
  //Serial.println(thisAddr);
  return (String)thisAddr;
}

float LEDControl::getTemp(uint8_t id) {
  //Test for a bad bus state and drop out before we get a crash.
  if (_s->getDS18Count() > _maxTemp) return 0;

  float temp;
  if (goodTemp[id] && _s->isConnected(tempID[id])) { //Trying the isconnected to try to reduce crashes.

    if (!_tempUnits) {
      temp = _s->getTempC(tempID[id]);
    } else {
      temp = _s->getTempF(tempID[id]);
    }
  } else {
    return 0;
  }
  if (temp == DEVICE_DISCONNECTED_C) {
    Serial.printf("Error: Could not read temperature data for device: %s\n", address2String(tempID[id]).c_str()); //This only spams if the device is theoretically connected but we couldn't read.
    return 0;
  }
  return temp;  //do the 1kfloat conversion.
}