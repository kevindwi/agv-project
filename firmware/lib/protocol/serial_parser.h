#pragma once

#include <stddef.h>
#include <stdint.h>

class SerialParser {
public:
  SerialParser();

  /**
   * @brief Memproses 1 byte aliran serial ASCII (`C,<linear>,<angular>\n`).
   * @return true jika satu frame perintah lengkap dan valid berhasil di-parse.
   */
  bool feed(char c, float &linear, float &angular);
  void reset();

private:
  bool parseLine(char *line, float &linear, float &angular);

  char _buffer[48];
  uint8_t _index;
  bool _discardLine;
};
