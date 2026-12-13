// Run from repository root:
// c++ -std=c++11 -Wall -Wextra -Werror -Itests/host tests/bno08x_reports.cpp src/sensors/BNO08x/BNO08x.cpp src/imu/IMUSensor.cpp -o /tmp/bno08x-reports && /tmp/bno08x-reports
#include "../src/sensors/BNO08x/BNO08x.h"
#include <cassert>

TwoWire Wire;
static uint32_t now;
uint32_t millis() { return now; }
uint32_t micros() { return now * 1000; }
void delay(uint32_t ms) { now += ms; }

using Bytes = std::vector<uint8_t>;
static Bytes add(Bytes x, const Bytes& y) {
  x.insert(x.end(), y.begin(), y.end());
  return x;
}
int main() {
  const Bytes base{0xFB,0,0,0,0};
  const Bytes accel{1,1,3,0,0,1,0,0,0,0};
  const Bytes turn{5,1,3,0,0,0,0,0,0x41,0x2D,0x41,0x2D,0,0};
  const Bytes identity{5,1,3,0,0,0,0,0,0,0,0,0x40,0,0};
  const Bytes rebase{0xFA,0,0,0,0};

  TwoWire first;
  BNO08x a;
  assert(a.beginI2C(first, 0x4B));
  first.queue(3, add(add(add(base, accel), rebase), turn)); // crosses a 28-byte transport chunk
  assert(a.update() && a.accelG().x > 0);
  assert(a.quaternion().z > .70707f && a.quaternion().z < .70711f);
  assert(a.rotationReportCount() == 1);

  first.queue(3, add(base, accel));
  assert(a.update() && a.rotationReportCount() == 1);

  first.queue(3, add(add(base, identity), identity));
  assert(a.update() && a.rotationReportCount() == 3 && a.quaternion().w == 1.0f);

  first.queue(3, add(base, Bytes(turn.begin(), turn.end() - 2)));
  assert(!a.update() && a.rotationReportCount() == 3 && a.quaternion().w == 1.0f);

  first.queue(3, add(add(base, accel), {0xEE}));
  assert(a.update() && a.rotationReportCount() == 3);

  TwoWire second;
  BNO08x b;
  assert(b.beginI2C(second, 0x4B));
  second.queue(3, add(add(base, turn), accel));
  second.queue(3, add(base, {0x10,1,3,0,0x04})); // complete five-byte report
  assert(b.update() && b.accelG().x > 0 && b.rotationReportCount() == 1 && b.tapCode() == 4);
}
