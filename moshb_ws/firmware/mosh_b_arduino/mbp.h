// MBP v1 line codec: build outgoing '$TYPE,f1,f2*HH\n' lines and parse incoming ones.
#ifndef MBP_H
#define MBP_H

#include <Arduino.h>

#define MBP_MAX_LINE 80      // bytes, including '$' and the line ending
#define MBP_MAX_FIELDS 7

// ---- building a line: begin, add fields, send (computes the checksum and writes it all at once)
class LineWriter {
public:
  void begin(char type);
  void addInt(long v);
  void addUInt(unsigned long v);
  void addChar(char c);
  void send();               // one Serial.write: a line never gets split by other output
private:
  char buf_[MBP_MAX_LINE + 1];
  uint8_t len_;
  void put(char c) { if (len_ < MBP_MAX_LINE - 4) buf_[len_++] = c; }
};

// ---- parsing a received line (without the '\n')
struct MbpMsg {
  char type;
  uint8_t n;                         // number of fields
  long f[MBP_MAX_FIELDS];
};

bool mbpParse(const char *line, uint8_t len, MbpMsg &msg);

#endif
