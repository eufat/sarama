// SPDX-License-Identifier: GPL-3.0-only
// The generated host-only copy enables the post-calibration path.
#include "calibrated.ino"
struct Tx {
  void write(const uint8_t *bytes, size_t n) {
    Serial1.rx.insert(Serial1.rx.end(), bytes, bytes + n);
  }
} tx;
void step() {
  now_ms += 20;
  loop();
}
int main() {
  setup();
  linkbus::Frame f = {0,1,1,0,0,500,-500,0,850,0};
  linkbus::send(tx,f);
  step();
  assert(inhibited && !remote);
  key('s');
  for (int i=0;i<41;++i) step();
  key('g');
  assert(!remote); // stale while settling
  f.seq++;
  linkbus::send(tx,f);
  step();
  key('g');
  step();
  assert(remote && !inhibited && mode=='l');
  f.seq++;
  f.wz=-500;
  linkbus::send(tx,f);
  step();
  assert(mode=='r');
  f.seq++;
  f.confidence=0;
  linkbus::send(tx,f);
  step();
  assert(mode=='s');
  for (int i=0;i<15;++i) {
    linkbus::send(tx,f); // duplicates cannot refresh the link
    step();
  }
  assert(!remote && inhibited && mode=='x');
  f.seq++;
  linkbus::send(tx,f);
  step();
  assert(!remote && inhibited);
  puts("Arming, turns, target loss, duplicate timeout and disarm passed.");
}
