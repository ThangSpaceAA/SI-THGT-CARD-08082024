#include <mspSerial.h>

mspSerial::mspSerial(HardwareSerial *SerIn, uint32_t baud) {
  _Serial = SerIn;
  _baud = baud;
}

void mspSerial::attachInterupt(callback_function_t callback) {

  _fuc_callback = callback;
  _Serial->begin(_baud);
}

//
void mspSerial::serialize8(uint8_t a) // Truyen 1 byte
{
  _Serial->write(a);
  checksum ^= a;
}

//
void mspSerial::serialize16(int16_t a) // Truyen 2 byte
{
  static uint8_t t;
  t = a;
  _Serial->write(t);
  checksum ^= t;
  t = (a >> 8) & 0xff;
  _Serial->write(t);
  checksum ^= t;
}

//
void mspSerial::serialize32(uint32_t a) // Truyen 4 byte
{
  static uint8_t t;
  t = a;
  _Serial->write(t);
  checksum ^= t;
  t = a >> 8;
  _Serial->write(t);
  checksum ^= t;
  t = a >> 16;
  _Serial->write(t);
  checksum ^= t;
  t = a >> 24;
  _Serial->write(t);
  checksum ^= t;
}

//
void mspSerial::headSerialResponse(
    uint8_t err, uint8_t s) // Ham dinh dang truyen chuan Multiwii
{
  serialize8('$');
  serialize8('M');
  serialize8(err ? '!' : '>');
  checksum = 0; // start calculating a new checksum
  serialize8(s);
  serialize8(cmdMSP);
}

//
void mspSerial::headSerialReply(uint8_t s) // Ham bao truyen bao nhieu byte
{
  headSerialResponse(0, s);
}

//
void mspSerial::headSerialError(uint8_t s) // Ham bao loi truyen
{
  headSerialResponse(1, s);
}

//
void mspSerial::tailSerialReply(void) // Truyen ma checksum
{
  serialize8(checksum);
}

//
uint8_t mspSerial::read8(void) // Read 1 byte
{
  return inBuf[indRX++] & 0xff;
}
//
uint16_t mspSerial::read16(void) // Read 2 byte
{
  uint16_t t = read8();
  t += (uint16_t)read8() << 8;
  return t;
}
//
int16_t mspSerial::readint16(void) //
{
  int16_t temp = (inBuf[indRX++]);
  temp = temp + ((inBuf[indRX++]) << 8);
  return temp;
}
//
uint32_t mspSerial::read32(void) // Read 4 byte
{
  uint32_t t = read16();
  t += (uint32_t)read16() << 16;
  return t;
}

//
void mspSerial::send_struct(uint8_t cmd, uint8_t *cb, uint8_t siz) {
  cmdMSP = cmd;
  headSerialReply(siz);
  while (siz--)
    serialize8(*cb++);
  tailSerialReply();
}

//
void mspSerial::send_byte(uint8_t cmd, uint8_t data) {
  cmdMSP = cmd;
  headSerialReply(1);
  serialize8(data);
  tailSerialReply();
}

//
bool mspSerial::readstruct(uint8_t *pt, uint8_t size) {
  if (indRX > dataSize || size > dataSize - indRX)
    return false;
  memcpy(pt, inBuf + indRX, size);
  indRX += size;
  return true;
}

// Giu lai cac byte chua xu ly. Khi mot khung bi ngat giua chung,
// cac byte nay co the chua phan dau cua khung tiep theo.
// Neu checksum dung, khong tim dau khung moi trong du lieu cua khung nay.
void mspSerial::parseFrames(bool expired) {
  while (used) {
    uint16_t drop = 1;
    if (frame[0] == '$' && (used < 2 || frame[1] == 'M') &&
        (used < 3 || frame[2] == '>')) {
      if (used < 4 || used < 6U + frame[3]) {
        if (!expired)
          return;
      } else {
        const uint16_t length = 6U + frame[3];
        uint8_t check = 0;
        for (uint16_t i = 3; i < length; ++i)
          check ^= frame[i];
        if (check == 0) {
          dataSize = frame[3];
          cmdMSP = frame[4];
          indRX = 0;
          memcpy(inBuf, frame + 5, dataSize);
          drop = length;
          if (_fuc_callback)
            _fuc_callback();
        }
      }
    }
    used -= drop;
    if (used)
      memmove(frame, frame + drop, used);
  }
}

void mspSerial::isr_event(void) {
  // Even a 261-byte frame takes less than 23 ms at 115200 baud.
  if (used && (uint32_t)(millis() - lastByte) >= 100U)
    parseFrames(true);
  while (_Serial->available()) {
    const int c = _Serial->read();
    if (c < 0)
      break;
    lastByte = millis();
    frame[used++] = (uint8_t)c;
    parseFrames(false);
  }
}

uint8_t mspSerial::getMSP(void) { return cmdMSP; }
