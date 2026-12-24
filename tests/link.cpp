// SPDX-License-Identifier: GPL-3.0-only
#include "../firmware/sarama/link.h"
#include <cassert>
using namespace linkbus;
struct Port {
  uint8_t b[18];
  void write(const uint8_t *p, unsigned n) { memcpy(b,p,n); }
};
int main() {
  assert(checksum("123456789",9)==0x29b1);
  Port p;
  Parser parser;
  Frame f = {0,1,65535,0,-200,300,0,0,900,0}, out;
  send(p,f);
  for (int i=0;i<7;i++) assert(!parser.feed(p.b[i],out,1));
  for (int i=0;i<18;i++) assert(parser.feed(p.b[i],out,1)==(i==17));
  assert(out.vy==-200);
  p.b[6]^=1;
  for (auto b:p.b) assert(!parser.feed(b,out,1));
  Watchdog w;
  assert(w.accept(f,0xfffffff0));
  assert(!w.accept(f,0));
  f.seq=0;
  assert(w.accept(f,1));
  assert(w.fresh(300) && !w.fresh(301));
  f.vx=-1001;
  assert(!w.accept(f,302));
}
