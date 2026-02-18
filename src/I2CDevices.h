#pragma once

#include <Arduino.h>


// ----- TMP275 Temperature Sensor Class ---------------------

class TMP275 {
  public:
    enum FaultQ   : uint8_t { FLT1 = 0b00, FLT2 = 0b01, FLT4 = 0b10, FLT6 = 0b11 };
    enum Polarity : uint8_t { LOW_POL = 0b0, HIGH_POL = 0b1 };
    enum Thermo   : uint8_t { COMP_MODE = 0b0, INT_MODE = 0b1 };    

    explicit TMP275(uint8_t address, TwoWire &wire = Wire) : _wire(wire), _addr(address) {}

    bool begin(uint8_t RB = 12, Thermo TM = INT_MODE, Polarity POL = LOW_POL, FaultQ FQ = FLT4);
    bool getConfig(uint8_t &config);
    bool setConfig(uint8_t RB, Thermo TM, Polarity POL, FaultQ FQ);
    bool getTemperature(float &temperature);

    // "reg" parameter -> use "LOW" for T-LOW register, "HIGH" fro T-HIGH register
    bool getAlert(uint8_t reg, float &result);

    // "reg" parameter -> use "LOW" for T-LOW register, "HIGH" fro T-HIGH register
    bool setAlert(uint8_t reg, float value);

    inline bool setResolution(uint8_t RB) { 
      if (RB < 9 || RB > 12) return false;
      CfgResBits = RB; return applyConfig();
    }
    inline bool setThermoMode(Thermo TM)  { CfgThermo = TM; return applyConfig(); }
    inline bool setPolarity(Polarity POL) { CfgPolarity = POL; return applyConfig(); }
    inline bool setFaultQueue(FaultQ FQ)  { CfgFQueue = FQ; return applyConfig(); }    

  private:
    static constexpr uint8_t TEMP_REG = 0x00;
    static constexpr uint8_t CONF_REG = 0x01;

    TwoWire &_wire; uint8_t _addr;
    uint8_t CfgResBits, CfgThermo, CfgPolarity, CfgFQueue; // configuration
    uint8_t SH; int16_t SB;
    float Resolution;

    bool devicePresent();
    bool setPointer(uint8_t reg);
    bool applyConfig();
    bool readByte(uint8_t &data);
    bool readWord(uint16_t &data);
    bool writeByte(uint8_t reg, uint8_t val);
    bool writeWord(uint8_t reg, uint16_t val);
};


// ----- BME280 Weather Sensor Class -------------------------

class BME280 {
  public:
    static constexpr uint8_t DEFAULT_ADDR  = 0x76;

    enum OSample : uint8_t { SMP1 = 0b001, SMP2 = 0b010, SMP4 = 0b011, SMP8 = 0b100, SMP16 = 0b101 };
    enum Standby : uint8_t { STB1 = 0b00000000, STB10 = 0b11000000, STB20 = 0b11100000, STB62 = 0b00100000,
      STB125 = 0b01000000, STB250 = 0b01100000, STB500 = 0b10000000, STB1000 = 0b10100000 };
    enum Filter  : uint8_t { OFF = 0b00000, COEF2 = 0b00100, COEF4 = 0b01000, COEF8 = 0b01100, COEF16 = 0b10000 };
    enum Mode    : uint8_t { SLEEP = 0b00, FORCED = 0b01, NORMAL = 0b11 };

    explicit BME280(uint8_t address = DEFAULT_ADDR, TwoWire &wire = Wire) : _wire(wire), _addr(address) {}

    bool begin(Mode mode = SLEEP, Standby standby = STB250, Filter filter = OFF, 
        OSample tOS = SMP8, OSample hOS = SMP8, OSample pOS = SMP8, bool reset = false);
    bool setConfig(Mode mode, Standby standby, Filter filter);

    inline bool getConfig(uint8_t &result)   { return readRegister(REG_CONFIG, result); }
    inline bool getCtrlMeas(uint8_t &result) { return readRegister(REG_CTRL_MEAS, result); }
    inline bool getCtrlHum(uint8_t &result)  { return readRegister(REG_CTRL_HUM, result); }

    bool readCompData(int32_t &temperature, uint32_t &humidity, uint32_t &pressure);

    // temp in °C, humidity in %RH, pressure in hPa or mb
    bool readSensors(float &temperature, float &humidity, float &pressure);

    bool readTemperature(float &temperature);
    bool readHumidity(float &humidity);
    bool readPressure(float &pressure);

  private:
    static constexpr uint8_t REG_RESET     = 0xE0;
    static constexpr uint8_t REG_CTRL_HUM  = 0xF2;
    static constexpr uint8_t REG_STATUS    = 0xF3;
    static constexpr uint8_t REG_CTRL_MEAS = 0xF4;
    static constexpr uint8_t REG_CONFIG    = 0xF5;
    static constexpr int     CONV_TIMEOUT  = 500;  // ms

    TwoWire &_wire; uint8_t _addr;
    uint8_t osTemp, osHum, osPres;
    uint8_t ChipMode;

    // calibration data
    int8_t   dig_H6;
    uint8_t  dig_H1, dig_H3;
    int16_t  dig_T2, dig_T3, dig_P2, dig_P3, dig_P4, dig_P5, dig_P6;
    int16_t  dig_P7, dig_P8, dig_P9, dig_H2, dig_H4, dig_H5;
    uint16_t dig_T1, dig_P1;
    int32_t  tmp_fine;

    bool devicePresent();
    bool readCalibrationData();
    bool readRawData(int32_t &rawTemp, int32_t &rawHum, int32_t &rawPres);

    // Returns temperature in 0.01 °C. Example: output of 2475 equals 24.75 °C.
    // *Note: call it always before Humidity and Pressure comps, to update tmp_fine
    int32_t compensateTemperature(int32_t rawTemp);

    // Returns relative humidity in %RH, in Q22.10 format. Example: output of 47445 equals 47445/1024 = 46.333 %RH   
    uint32_t compensateHumidity(int32_t rawHum);
    
    // Returns pressure in Pascals. Example: output of 96386 equals 96386 Pa, equals 963.86 hPa or mb. 
    uint32_t compensatePressure(int32_t rawPres);

    bool writeRegister(uint8_t reg, uint8_t val);
    bool readRegister(uint8_t reg, uint8_t &result);
    bool readBytes(uint8_t reg, uint8_t *buf, uint8_t len);
};

// ----- AHT25 Temperature/Humidity Sensor Class -------------

class AHT25 {
  public:
    static constexpr uint8_t DEFAULT_ADDR = 0x38;

    explicit AHT25(uint8_t address = DEFAULT_ADDR, TwoWire &wire = Wire) : _wire(wire), _addr(address) {}

    bool begin(bool crc = true, bool power_up = true);
    bool softResetAndInit();
    
    // temp in °C, humidity in %RH
    bool readSensors(float &temperature, float &humidity);

  private:
    static constexpr uint8_t CMD_MEASURE   = 0xAC;  // 1010.1100
    static constexpr uint8_t CMD_RESET     = 0xBA;  // 1011.1010
    static constexpr int16_t CONV_TIMEOUT  = 500;   // ms

    TwoWire &_wire; uint8_t _addr;
    bool _checkCRC = false;

    bool devicePresent();
    bool readStatus(uint8_t &stat);
    bool JH_Reset_REG(uint8_t reg);
    bool CRC8Check(const uint8_t *data, uint8_t len);
};

