#ifndef ARDUINONRF_IMU_BMI270_CONFIG_H
#define ARDUINONRF_IMU_BMI270_CONFIG_H

#include <Arduino.h>

#include <stddef.h>
#include <stdint.h>

// AVR needs flash storage. Memory-mapped cores such as ArduinoNRF
// can keep this const image in flash without a PROGMEM definition.
#if defined(__AVR__) || defined(PROGMEM)
#define NIMU_BMI270_STORAGE PROGMEM
#else
#define NIMU_BMI270_STORAGE
#endif

namespace nimu {
namespace bmi270 {

// Bosch Sensortec's standard BMI270 configuration image. It is distributed
// with the BMI270 SensorAPI under BSD-3-Clause; the complete notice is kept in
// LICENSE.Bosch.txt beside this file. Keeping the image in one .cpp avoids a
// copy in every translation unit. PROGMEM prevents it consuming scarce SRAM
// on AVR, while the driver performs architecture-correct byte reads.
extern const uint8_t kDefaultConfigImage[8192] NIMU_BMI270_STORAGE;
static const size_t kDefaultConfigImageLength = 8192;

}  // namespace bmi270
}  // namespace nimu

#endif  // ARDUINONRF_IMU_BMI270_CONFIG_H
