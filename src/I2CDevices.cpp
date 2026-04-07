#include <Arduino.h>
#include <Wire.h>
#include "I2CDevices.h"


// ----- TMP275 Temperature Sensor Class ---------------------

bool TMP275::begin(uint8_t RB, Thermo TM, Polarity POL, FaultQ FQ) {
  if (!devicePresent() || RB < 9 || RB > 12) return false;
  return setConfig(RB, TM, POL, FQ);
}

bool TMP275::getConfig(uint8_t &config) {
  if (!setPointer(CONF_REG) || !readByte(config) || !setPointer(TEMP_REG)) return false;
  return true;
}

bool TMP275::setConfig(uint8_t RB, Thermo TM, Polarity POL, FaultQ FQ) {
  if (RB < 9 || RB > 12) return false;
  CfgResBits = RB; CfgThermo = TM; CfgPolarity = POL; CfgFQueue = FQ;
  return applyConfig();
}

bool TMP275::getTemperature(float &temperature) {
  uint16_t raw;
  if (!readWord(raw)) return false;
  int16_t value = (raw >> SH);
  value = (value ^ SB) - SB;
  temperature = (float)value * Resolution;
  return true;
}

bool TMP275::getAlert(uint8_t reg, float &result) {  
  uint16_t raw;
  if (!setPointer((0b10 | reg) & 0b11) || !readWord(raw) || !setPointer(TEMP_REG)) return false;
  int16_t value = raw >> 4;
  value = (value ^ 0x800) - 0x800;
  result = value * 0.0625f;
  return true;
}

bool TMP275::setAlert(uint8_t reg, float value) {
  reg = (0b10 | reg) & 0b11;
  if (value < -55 || value > 127) return false;
  int16_t raw = (int16_t)(value / 0.0625f);
  if (raw < 0) raw += (1 << 12);
  raw <<= 4;
  if (!writeWord(reg, raw) || !setPointer(TEMP_REG)) return false;
  return true;
}

    // ----- Private -----

bool TMP275::devicePresent() {
  _wire.beginTransmission(_addr);
  return _wire.endTransmission() == 0;
}

bool TMP275::setPointer(uint8_t reg) {
  _wire.beginTransmission(_addr);
  _wire.write(reg);
  return _wire.endTransmission() == 0;
}    

bool TMP275::applyConfig() {
  uint8_t CFG = 0;
  CFG |= ((CfgResBits - 9) & 0b11) << 5;
  CFG |= (CfgThermo & 0b1) << 1;
  CFG |= (CfgPolarity & 0b1) << 2;
  CFG |= (CfgFQueue & 0b11) << 3;
  SH = 16 - CfgResBits;
  SB = 1 << (CfgResBits - 1);
  Resolution = 128.0f / SB;
  if (!writeByte(CONF_REG, CFG) || !setPointer(TEMP_REG)) return false;
  return true;
}

bool TMP275::readByte(uint8_t &data) {
  if (_wire.requestFrom(_addr, 1) != 1) return false;
  data = _wire.read(); return true;
}

bool TMP275::readWord(uint16_t &data) {
  if (_wire.requestFrom(_addr, 2) != 2) return false;
  data = (uint16_t(_wire.read()) << 8) | uint16_t(_wire.read());
  return true;
}

bool TMP275::writeByte(uint8_t reg, uint8_t val) {
  _wire.beginTransmission(_addr);
  _wire.write(reg);
  _wire.write(val);
  return _wire.endTransmission() == 0;
}

bool TMP275::writeWord(uint8_t reg, uint16_t val) {
  _wire.beginTransmission(_addr);
  _wire.write(reg);
  _wire.write((val >> 8) & 0xFF);
  _wire.write(val & 0xFF);
  return _wire.endTransmission() == 0;
}


// ----- BME280 Weather Sensor Class -------------------------

bool BME280::begin(Mode mode, Standby standby, Filter filter, 
    OSample tOS, OSample hOS, OSample pOS, bool reset) {
  if (reset) { if (!writeRegister(REG_RESET, 0xB6)) return false; delay(50); }
  if (!devicePresent() || !readCalibrationData()) return false;
  ChipMode = mode; osTemp = tOS; osHum = hOS; osPres = pOS;
  if (!writeRegister(REG_CTRL_HUM, osHum) || !setConfig(mode, standby, filter)) return false;
  return true;
}

bool BME280::setConfig(Mode mode, Standby standby, Filter filter) {
  if (!writeRegister(REG_CTRL_MEAS, osTemp << 5 | osPres << 2 | SLEEP)) return false; delay(5);
  if (!writeRegister(REG_CONFIG, static_cast<uint8_t>(standby) | static_cast<uint8_t>(filter)) ||
    !writeRegister(REG_CTRL_MEAS, osTemp << 5 | osPres << 2 | static_cast<uint8_t>(mode))) return false;
  ChipMode = mode; return true; 
}

bool BME280::readCompData(int32_t &temperature, uint32_t &humidity, uint32_t &pressure) {
  int32_t rawTemp, rawHum, rawPres;
  if (!readRawData(rawTemp, rawHum, rawPres)) return false;
  temperature = compensateTemperature(rawTemp);
  humidity = compensateHumidity(rawHum);
  pressure = compensatePressure(rawPres);
  return true;
}

bool BME280::readSensors(float &temperature, float &humidity, float &pressure) {
  int32_t temp; uint32_t hum, pres;
  if (!readCompData(temp, hum, pres)) return false;
  temperature = temp / 100.0f;
  humidity = hum / 1024.0f;
  pressure = pres / 100.0f;
  return true;
}

bool BME280::readTemperature(float &temperature) {
  int32_t rawTemp, rawHum, rawPres;
  if (!readRawData(rawTemp, rawHum, rawPres)) return false;
  int32_t compTemp = compensateTemperature(rawTemp);
  temperature = compTemp / 100.0f;
  return true;
}

bool BME280::readHumidity(float &humidity) {
  int32_t rawTemp, rawHum, rawPres;
  if (!readRawData(rawTemp, rawHum, rawPres)) return false;
  compensateTemperature(rawTemp);
  uint32_t compHum = compensateHumidity(rawHum);
  humidity = compHum / 1024.0f;
  return true;
}

bool BME280::readPressure(float &pressure) {
  int32_t rawTemp, rawHum, rawPres;
  if (!readRawData(rawTemp, rawHum, rawPres)) return false;
  compensateTemperature(rawTemp);
  uint32_t compPres = compensatePressure(rawPres);
  pressure = compPres / 100.0f;
  return true;
}

    // ----- Private -----

bool BME280::devicePresent() {
  _wire.beginTransmission(_addr);
  return _wire.endTransmission() == 0;
}

bool BME280::readCalibrationData() {
  uint8_t calib[26];
  if (!readBytes(0x88, calib, 26)) return false;
  dig_T1 = (calib[1]  << 8) | calib[0];
  dig_T2 = (calib[3]  << 8) | calib[2];
  dig_T3 = (calib[5]  << 8) | calib[4];
  dig_P1 = (calib[7]  << 8) | calib[6];
  dig_P2 = (calib[9]  << 8) | calib[8];
  dig_P3 = (calib[11] << 8) | calib[10];
  dig_P4 = (calib[13] << 8) | calib[12];
  dig_P5 = (calib[15] << 8) | calib[14];
  dig_P6 = (calib[17] << 8) | calib[16];
  dig_P7 = (calib[19] << 8) | calib[18];
  dig_P8 = (calib[21] << 8) | calib[20];
  dig_P9 = (calib[23] << 8) | calib[22];
  dig_H1 = calib[25]; 
  if (!readBytes(0xE1, calib, 7)) return false;
  dig_H2 = (calib[1] << 8) | calib[0];
  dig_H3 = calib[2];
  dig_H4 = (calib[3] << 4) | (calib[4] & 0x0F);
  dig_H5 = (calib[5] << 4) | (calib[4] >> 4);
  dig_H6 = (int8_t)calib[6];      
  return true;
}  

bool BME280::readRawData(int32_t &rawTemp, int32_t &rawHum, int32_t &rawPres) {
  if (ChipMode == FORCED) {
    if (!writeRegister(REG_CTRL_MEAS, osTemp << 5 | osPres << 2 | FORCED)) return false;
    int16_t count = CONV_TIMEOUT; uint8_t stat = 0x08;
    while ( ((stat & 0x08) == 0x08) && (count > 0) ) { 
      delay(10); count -= 10;
      if (!readRegister(REG_STATUS, stat)) return false; } 
    if (count <= 0) return false;  // timeout !
  } 
  uint8_t data[8];
  if (!readBytes(0xF7, data, 8)) return false;
  rawPres = ((int32_t)data[0] << 12) | ((int32_t)data[1] << 4) | ((int32_t)data[2] >> 4);
  rawTemp = ((int32_t)data[3] << 12) | ((int32_t)data[4] << 4) | ((int32_t)data[5] >> 4);
  rawHum  = ((int32_t)data[6] << 8)  | (int32_t)data[7];
  return true;
}    

int32_t BME280::compensateTemperature(int32_t rawTemp) {
  int32_t var1, var2;
  var1 = ( ((rawTemp >> 3) - ((int32_t)dig_T1 << 1)) * (int32_t)dig_T2 ) >> 11;
  var2 = ((( ((rawTemp >> 4) - (int32_t)dig_T1) * 
    ((rawTemp >> 4) - (int32_t)dig_T1) ) >> 12) * (int32_t)dig_T3) >> 14;
  tmp_fine = var1 + var2;
  return (tmp_fine * 5 + 128) >> 8;
}    

uint32_t BME280::compensateHumidity(int32_t rawHum) {
  int32_t v_x1 = tmp_fine - (int32_t)76800;
  v_x1 = ((((rawHum << 14) - ((int32_t)dig_H4 << 20) - ((int32_t)dig_H5 * v_x1)) + (int32_t)16384) >> 15) *
    (( ( ((((v_x1 * (int32_t)dig_H6) >> 10) * (((v_x1 * (int32_t)dig_H3) >> 11) + (int32_t)32768)) >> 10) + 
    (int32_t)2097152 ) * (int32_t)dig_H2 + 8192) >> 14);
  v_x1 = v_x1 - (( (((v_x1 >> 15) * (v_x1 >> 15)) >> 7) * (int32_t)dig_H1 ) >> 4);
  if (v_x1 < 0) v_x1 = 0; if (v_x1 > 419430400) v_x1 = 419430400;
  return (uint32_t)(v_x1 >> 12);      
}

uint32_t BME280::compensatePressure(int32_t rawPres) {
  int32_t var1, var2; uint32_t pres;
  var1 = ((int32_t)tmp_fine >> 1) - (int32_t)64000;
  var2 = (((var1 >> 2) * (var1 >> 2)) >> 11) * (int32_t)dig_P6;
  var2 = var2 + ((var1 * (int32_t)dig_P5) << 1);
  var2 = (var2 >> 2) + ((int32_t)dig_P4 << 16);
  var1 = (((dig_P3 * (((var1 >> 2) * (var1 >> 2)) >> 13)) >> 3) + (((int32_t)dig_P2 * var1) >> 1)) >> 18;
  var1 = ((32768 + var1) * (int32_t)dig_P1) >> 15;
  if (var1 == 0) return 0;  // avoid division by zero
  pres = ((uint32_t)((int32_t)1048576 - rawPres) - (var2 >> 12)) * 3125;
  if (pres < 0x80000000) pres = (pres << 1) / (uint32_t)var1; else pres = (pres / (uint32_t)var1) * 2;
  var1 = ((int32_t)dig_P9 * (int32_t)(((pres >> 3) * (pres >> 3)) >> 13)) >> 12;
  var2 = ((int32_t)(pres >> 2) * (int32_t)dig_P8) >> 13;
  return (uint32_t)((int32_t)pres + ((var1 + var2 + dig_P7) >> 4));
}

bool BME280::writeRegister(uint8_t reg, uint8_t val) {
  _wire.beginTransmission(_addr);
  _wire.write(reg);
  _wire.write(val);
  return _wire.endTransmission() == 0;
}  

bool BME280::readRegister(uint8_t reg, uint8_t &result) {
  _wire.beginTransmission(_addr);
  _wire.write(reg);
  if (_wire.endTransmission(false) != 0) return false;   // false -> repeated start !
  if (_wire.requestFrom(_addr, 1) != 1) return false;
  result = _wire.read(); return true;
}    

bool BME280::readBytes(uint8_t reg, uint8_t *buf, uint8_t len) {
  _wire.beginTransmission(_addr);
  _wire.write(reg);
  if (_wire.endTransmission(false) != 0) return false;   // false -> repeated start !
  if (_wire.requestFrom(_addr, len) != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = _wire.read();
  return true;
}


// ----- AHT25 Temperature/Humidity Sensor Class -------------

bool AHT25::begin(bool crc, bool power_up) {
  _checkCRC = crc;
  if (power_up) delay(200);
  if (!devicePresent() || !softResetAndInit()) return false;
  return true;
}

bool AHT25::softResetAndInit() {
  _wire.beginTransmission(_addr);
  _wire.write(CMD_RESET);
  if (_wire.endTransmission() != 0) return false;
  delay(30);
  uint8_t stat;
  if (!readStatus(stat)) return false;
  if ((stat & 0x18) != 0x18) {
    if (!JH_Reset_REG(0x1B) || !JH_Reset_REG(0x1C) || !JH_Reset_REG(0x1E)) return false;
  delay(10); }
  return true;
}

bool AHT25::readSensors(float &temperature, float &humidity) {
  _wire.beginTransmission(_addr);
  _wire.write(CMD_MEASURE);
  _wire.write(0x33); _wire.write(0x00);
  if (_wire.endTransmission() != 0) return false;
  delay(80); int16_t count = CONV_TIMEOUT - 80; uint8_t stat;
  if (!readStatus(stat)) return false;
  while ( ((stat & 0x80) == 0x80) && (count > 0) ) { 
    delay(20); count -= 20;
    if (!readStatus(stat)) return false; } 
  if (count <= 0) return false;  // timeout !
  if (_wire.requestFrom(_addr, 7) != 7) return false;
  uint8_t data[7];
  for (uint8_t i = 0; i < 7; i++) data[i] = _wire.read();
  if (_checkCRC && !CRC8Check(data, 7)) return false;
  uint32_t rawHum = (uint32_t)data[1] << 12 | (uint32_t)data[2] << 4 | (uint32_t)data[3] >> 4;
  uint32_t rawTmp = (uint32_t)(data[3] & 0x0F) << 16 | (uint32_t)data[4] << 8 | (uint32_t)data[5];
  humidity = (rawHum / 1048576.0f) * 100.0f;
  temperature = (rawTmp / 1048576.0f) * 200.0f - 50.0f;  
  return true;    
}

    // ----- Private -----

bool AHT25::devicePresent() {
  _wire.beginTransmission(_addr);
  return _wire.endTransmission() == 0;
}    

bool AHT25::readStatus(uint8_t &stat) { 
  size_t bRead = _wire.requestFrom(_addr, 1);
  stat = _wire.read();
  return bRead == 1; 
}

bool AHT25::JH_Reset_REG(uint8_t reg) {
  _wire.beginTransmission(_addr);
  _wire.write(reg);
  _wire.write(0x00);
  _wire.write(0x00);
  if (_wire.endTransmission() != 0) return false;
  delay(5);
  if (_wire.requestFrom(_addr, 3) != 3) return false;
  uint8_t data[3];
  for (uint8_t i = 0; i < 3; i++) data[i] = _wire.read();
  delay(10);
  _wire.beginTransmission(_addr);
  _wire.write(0xB0 | reg);
  _wire.write(data[1]);
  _wire.write(data[2]);
  return _wire.endTransmission() == 0;
}

bool AHT25::CRC8Check(const uint8_t *data, uint8_t len) {
  uint8_t crc = 0xFF;
  for (uint8_t i = 0; i < len-1; i++) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; b++)
      if (crc & 0x80) crc = (crc << 1) ^ 0x31; else crc <<= 1;
  }
  return crc == data[len - 1];
}



