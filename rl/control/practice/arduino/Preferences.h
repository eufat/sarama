// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include "Arduino.h"
struct Preferences {  // one block, kept in a file
  void begin(const char *, bool) {}
  size_t getBytesLength(const char *) { FILE *f = fopen(board.store.c_str(), "rb"); if (!f) return 0; fseek(f, 0, SEEK_END); size_t n = ftell(f); fclose(f); return n; }
  void getBytes(const char *, void *p, size_t n) { FILE *f = fopen(board.store.c_str(), "rb"); if (f) { if (fread(p, 1, n, f)) {} fclose(f); } }
  void putBytes(const char *, const void *p, size_t n) { FILE *f = fopen(board.store.c_str(), "wb"); if (f) { fwrite(p, 1, n, f); fclose(f); } }
};
