// A direct-I2C QMC6309 clears both ready and overflow on reading 09h.
#include "../src/QMC6309.h"
#include <cassert>
#include <cstring>

TwoWire Wire;
void delay(uint32_t) {}
static uint8_t status;
static bool statusError, dataError;
static unsigned bursts;
static uint8_t sample[] = {0xa0, 0x0f, 0x60, 0xf0, 0, 0}; // +1 G, -1 G, 0 G

namespace nimu {
void IMUBus::beginI2C(TwoWire&, uint8_t address, uint32_t) {
  assert(address == 0x7c);
}
IMUStatus IMUBus::writeRegister(uint8_t reg, uint8_t value) {
  if (reg == 0x0b && value == 0x80) status = 0;
  return IMUStatus::Ok;
}
IMUStatus IMUBus::readRegister(uint8_t reg, uint8_t& value) {
  if (reg == 0) {
    value = 0x90;
    return IMUStatus::Ok;
  }
  assert(reg == 9);
  if (statusError) return IMUStatus::BusError;
  value = status;
  status = 0;
  return IMUStatus::Ok;
}
IMUStatus IMUBus::readRegisters(uint8_t reg, uint8_t* data, size_t size) {
  assert(reg == 1 && size == sizeof(sample));
  ++bursts;
  if (dataError) return IMUStatus::BusError;
  std::memcpy(data, sample, size);
  return IMUStatus::Ok;
}
}  // namespace nimu

int main() {
  QMC6309 compass;
  assert(compass.begin());
  assert(!compass.update() && bursts == 0);
  status = 0x19;
  assert(compass.update() && bursts == 1);
  assert(compass.magUT().x == 100 && compass.magUT().y == -100);
  assert(!compass.update() && bursts == 1);
  sample[0] = sample[1] = 0;
  status = 3;
  assert(!compass.update() && bursts == 1);
  status = 3;
  assert(!compass.dataReady() && !compass.update());
  status = 1;
  assert(compass.dataReady() && status == 0);
  status = 3; // A later conversion overflowed before the sample was read.
  assert(!compass.update() && bursts == 1);
  status = 1;
  assert(compass.dataReady());
  statusError = true;
  assert(!compass.update());
  statusError = false;
  assert(!compass.update() && bursts == 1);
  status = 1;
  dataError = true;
  assert(!compass.update() && bursts == 2);
  dataError = false;
  assert(!compass.update() && compass.magUT().x == 100);
  status = 1;
  assert(compass.dataReady() && compass.reset() && !compass.update());
  assert(compass.begin());
  status = 1;
  assert(compass.dataReady() && compass.dataReady());
  assert(compass.update() && compass.magUT().x == 0 && bursts == 3);
  assert(!compass.update() && bursts == 3);
}
