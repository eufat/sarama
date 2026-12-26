// SPDX-License-Identifier: GPL-3.0-only
// firmware/head/main.cpp, unchanged, as a library for practice/robot.py: the board with the Wi-Fi and the
// camera. Its camera sees what the simulation draws.
#include "Arduino.h"
Board board;
#define SIMULATED
#include "../firmware/head/main.cpp"
#include <ImageIO/ImageIO.h>
extern "C" {
void start(int wire, int sensor) {
  board.wire = wire, pics.sensor = sensor;
  setup();
  std::thread([] { for (;;) loop(); }).detach();
}
void plug(int wire) { board.wire = wire; }
int watched() { return pictures; }
void picture(const uint8_t *rgb, int w, int h) {  // 8 bits a colour
  CGColorSpaceRef space = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
  CFDataRef raw = CFDataCreate(nullptr, rgb, 3L * w * h);
  CGDataProviderRef from = CGDataProviderCreateWithCFData(raw);
  CGImageRef image = CGImageCreate(w, h, 8, 24, 3 * w, space, kCGImageAlphaNone, from, nullptr, false, kCGRenderingIntentDefault);
  CFMutableDataRef out = CFDataCreateMutable(nullptr, 0);
  CGImageDestinationRef to = CGImageDestinationCreateWithData(out, CFSTR("public.jpeg"), 1, nullptr);
  const float q = .6f;
  CFNumberRef quality = CFNumberCreate(nullptr, kCFNumberFloatType, &q);
  const void *k[] = {kCGImageDestinationLossyCompressionQuality}, *v[] = {quality};
  CFDictionaryRef how = CFDictionaryCreate(nullptr, k, v, 1, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
  CGImageDestinationAddImage(to, image, how);
  if (CGImageDestinationFinalize(to)) {
    std::lock_guard<std::mutex> g(pics.m);
    pics.now.assign(CFDataGetBytePtr(out), CFDataGetBytePtr(out) + CFDataGetLength(out));
  }
  for (CFTypeRef r : {(CFTypeRef)how, (CFTypeRef)quality, (CFTypeRef)to, (CFTypeRef)out, (CFTypeRef)image, (CFTypeRef)from, (CFTypeRef)raw, (CFTypeRef)space}) CFRelease(r);
}
}
