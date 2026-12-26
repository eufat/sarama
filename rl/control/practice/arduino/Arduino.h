// SPDX-License-Identifier: GPL-3.0-only
// Just enough of the ESP32's Arduino to run the programs in firmware/ on this computer. The sensors
// and servos end in the plain arrays of `Board`, which practice/robot.py joins to the simulation.
#pragma once
#ifdef __APPLE__
#include <mach/mach.h>
#include <mach/mach_time.h>
#include <pthread.h>
#endif
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <map>
#include <math.h>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include <fcntl.h>
#include <unistd.h>
using std::max;
using std::min;

struct Board {
  std::atomic<uint32_t> duty[12];
  std::atomic<int16_t> imu[7];   // raw numbers, as in the sensor's registers
  std::atomic<int> range{-1};    // mm, -1: nothing
  std::atomic<bool> imuThere{true}, button{false};
  std::atomic<int> signal{-52};
  std::atomic<bool> servoPower{false}, asleep{false};
  std::atomic<bool> servoBoard{true};        // the PCA9685 answers
  std::atomic<int> wire{-1};                 // the two wires to the other board
  std::atomic<int> pack{8100}, first{4050};  // mV at the battery
  std::atomic<bool> quit{false};
  std::string store;             // file that stands in for the chip's memory
  int port = 0;
};
extern Board board;

#define INPUT_PULLUP 5
inline int64_t esp_timer_get_time() {
  static const auto t0 = std::chrono::steady_clock::now();
  return std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - t0).count();
}
inline uint32_t millis() { return uint32_t(esp_timer_get_time() / 1000); }
inline void delay(uint32_t ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
inline void delayMicroseconds(uint32_t us) { std::this_thread::sleep_for(std::chrono::microseconds(us)); }
inline void vTaskDelay(uint32_t ms) { delay(ms); }
inline void pinMode(int, int) {}
inline bool digitalRead(int) { return !board.button; }
#define HIGH 1
#define LOW 0
#define OUTPUT 3
#ifdef S3_BOARD  // IO14 low lets the pulses out
inline void digitalWrite(int pin, int v) { if (pin == 14) board.servoPower = !v; }
#else
inline void digitalWrite(int pin, int v) { if (pin == 2) board.servoPower = v; }
#endif
inline uint32_t analogReadMilliVolts(int pin) { return pin == 34 ? board.pack * 100 / 430 : pin == 35 ? board.first / 2 : pin == 1 ? board.pack * 10 / 49 : 0; }
enum { ADC_6db, ADC_11db };
inline void analogSetPinAttenuation(int, int) {}
inline void esp_deep_sleep_start() { board.asleep = true; for (;;) std::this_thread::sleep_for(std::chrono::seconds(1)); }

inline double ledcSetup(int, int hz, int) { return hz; }
inline void ledcAttachPin(int, int) {}
inline void ledcWrite(int i, uint32_t d) { board.duty[i] = d; }

typedef std::mutex portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED {}
#define portENTER_CRITICAL(m) (m)->lock()
#define portEXIT_CRITICAL(m) (m)->unlock()
// macOS wakes ordinary programs milliseconds late to save power; the chip does not. This asks for the
// timing that sound programs get.
inline void onTime() {
#ifdef __APPLE__
  mach_timebase_info_data_t b;
  mach_timebase_info(&b);
  const double ms = 1e6 * b.denom / b.numer;
  thread_time_constraint_policy_data_t p{uint32_t(5 * ms), uint32_t(.5 * ms), uint32_t(2 * ms), 1};
  thread_policy_set(pthread_mach_thread_np(pthread_self()), THREAD_TIME_CONSTRAINT_POLICY, thread_policy_t(&p), THREAD_TIME_CONSTRAINT_POLICY_COUNT);
#endif
}
inline void xTaskCreatePinnedToCore(void (*f)(void *), const char *, int, void *arg, int, void *, int) { std::thread([=] { onTime(); f(arg); }).detach(); }

struct SerialPort {
  void begin(int) {}
  void println(const char *s) { printf("%s\n", s); }
  void printf(const char *f, ...) { va_list a; va_start(a, f); ::printf("robot: "); vprintf(f, a); va_end(a); fflush(stdout); }
};
inline SerialPort Serial;
#define SERIAL_8N1 0
struct WirePort {  // Serial1: the line between the two boards
  uint8_t b[512]; int at = 0, have = 0;
  void setTxBufferSize(int) {}
  void begin(uint32_t, int, int, int) {}
  int available() {
    if (at < have) return have - at;
    const int fd = board.wire;
    const ssize_t n = fd < 0 ? 0 : ::read(fd, b, sizeof b);
    at = 0, have = n > 0 ? int(n) : 0;
    return have;
  }
  int read() { return available() ? b[at++] : -1; }
  void write(const uint8_t *d, size_t n) { const int fd = board.wire; if (fd >= 0 && ::write(fd, d, n) < 0) {} }
};
inline WirePort Serial1;
inline bool psramFound() { return true; }
