#include "mpu9250.hpp"

#include <iomanip>
#include <iostream>
#include <map>

class Registers final : public rover_imu::Registers {
public:
  rover_imu::Bytes read(uint8_t reg, uint16_t length) override
  {
    auto bytes = reads.at(reg);
    bytes.resize(length);
    return bytes;
  }

  void write(uint8_t reg, uint8_t value) override
  {
    std::cout << static_cast<int>(reg) << ':' << static_cast<int>(value) << ' ';
  }

  std::map<uint8_t, rover_imu::Bytes> reads;
};

int main()
{
  std::cout << std::setprecision(17);
  for (int spi : {0, 1}) {
    for (int id : {0x70, 0x71, 0x73}) {
      Registers registers;
      registers.reads[0x75] = {static_cast<uint8_t>(id)};
      registers.reads[0x49] = {static_cast<uint8_t>(id == 0x71 ? 0x48 : 0), 128, 255};
      registers.reads[0x3a] = {0x10};
      rover_imu::Mpu9250 mpu(registers, spi, [](auto) {});
      mpu.start();
      mpu.read_fifo();
      std::cout << mpu.has_mag << ' ' << mpu.fifo_overflows << '\n';
    }
  }
  for (const auto & sample : rover_imu::Mpu9250::parse_fifo(
      {128,0,127,255,0,0,254,121,2,34,16,0,0,1,255,255,0,7,0,2,0,3,0,4,17})) {
    for (const auto value : sample.gyro) {std::cout << value << ' ';}
    for (const auto value : sample.accel) {std::cout << value << ' ';}
  }
  const auto mag = rover_imu::Mpu9250::convert_mag({1,255,2,1,3,0,0}, {.8,1.,1.2});
  for (const auto value : *mag) {std::cout << value << ' ';}
  std::cout << '\n';
  return rover_imu::Mpu9250::convert_mag({1,255,2,1,3,0,8}, {.8,1.,1.2}).has_value();
}
