#include "dxl_protocol.hpp"

#include <fcntl.h>
#include <poll.h>
#include <unistd.h>

#include <cstdlib>
#include <future>
#include <iostream>

namespace
{
using namespace rover_drive;
using dxl::Bytes;

void check(bool condition, const char * failure)
{
  if (!condition) {
    throw std::runtime_error(failure);
  }
}

class Pty
{
public:
  Pty() : fd_(::posix_openpt(O_RDWR | O_NOCTTY | O_CLOEXEC))
  {
    if (fd_ < 0 || ::grantpt(fd_) != 0 || ::unlockpt(fd_) != 0) {
      if (fd_ >= 0) {
        ::close(fd_);
      }
      throw std::runtime_error("cannot open pseudo-terminal");
    }
  }
  ~Pty() {::close(fd_);}

  std::string port() const
  {
    const auto * slave = ::ptsname(fd_);
    check(slave, "cannot resolve pseudo-terminal slave");
    return slave;
  }

  void expect(const Bytes & expected) const
  {
    Bytes received(expected.size());
    size_t offset = 0;
    while (offset < received.size()) {
      pollfd request{fd_, POLLIN, 0};
      check(::poll(&request, 1, 1000) == 1 && (request.revents & POLLIN), "servo request timeout");
      const auto count = ::read(fd_, received.data() + offset, received.size() - offset);
      check(count > 0, "cannot read servo request");
      offset += static_cast<size_t>(count);
    }
    check(received == expected, "unexpected Protocol 2.0 request");
  }

  void respond(const Bytes & packet) const
  {
    check(::write(fd_, packet.data(), packet.size()) == static_cast<ssize_t>(packet.size()), "servo response failed");
  }

private:
  int fd_;
};
}  // namespace

int main()
{
  try {
    Pty device;
    auto bus = make_dxl_bus(device.port(), 4500000);
    const MotorIds ids{1, 2};
    const Goals goals{{{1, -30}, {2, 30}, {3, 0}, {4, -1}}};
    auto servo = std::async(std::launch::async, [&]() {
      device.expect(dxl::packet(1, dxl::ping, {}));
      device.respond(dxl::packet(1, dxl::status, {0, 0x10, 0x04, 1}));
      device.expect(dxl::packet(2, dxl::read, {operating_mode, 0, 1, 0}));
      device.respond(dxl::packet(2, dxl::status, {0, extended_position_mode}));
      device.expect(dxl::packet(1, dxl::write, {operating_mode, 0, velocity_mode}));
      device.respond(dxl::packet(1, dxl::status, {0}));

      const auto request = dxl::sync_read_packet(ids);
      const auto first = dxl::packet(1, dxl::status, {0x80,
        0xff, 0xff, 0xfd, 0xff, 0xff, 0xff, 0x00, 0xf8, 0xff, 0xff});
      const auto second = dxl::packet(2, dxl::status, {0,
        10, 0, 0, 0, 0, 0, 0x00, 0x08, 0, 0});
      device.expect(request);
      device.respond({0x11, 0xff, 0x10});
      device.respond(Bytes(first.begin(), first.begin() + 4));
      auto tail = Bytes(first.begin() + 4, first.end());
      tail.insert(tail.end(), second.begin(), second.end());
      device.respond(tail);
      device.expect(dxl::sync_write_packet(goal_velocity, goals));

      device.expect(request);
      auto corrupt = first;
      corrupt.back() ^= 1;
      device.respond(corrupt);
      device.expect(request);  // No reply exercises the serial timeout.
      device.expect(dxl::packet(1, dxl::write, {torque_enable, 0, 0}));
      device.respond(dxl::packet(1, dxl::status, {3}));
    });
    check(bus->ping(1) == 1040, "ping did not decode model number");
    check(bus->read1(2, operating_mode) == extended_position_mode, "bad mode read");
    bus->write1(1, operating_mode, velocity_mode);
    bus->setup_reader(ids);
    const auto state = bus->read_state();
    check(state && (*state)[1].current == -1 && (*state)[1].velocity == -3 && (*state)[1].position == -2048 &&
      (*state)[2].current == 10 && (*state)[2].position == 2048, "bad signed or stuffed encoder feedback");
    check(bus->sync_write4(goal_velocity, goals), "goal packet failed to send");
    check(!bus->read_state(), "CRC fault yielded encoder feedback");
    check(!bus->read_state(), "timeout yielded encoder feedback");
    bool write_failed = false;
    try {
      bus->write1(1, torque_enable, 0);
    } catch (const BusError &) {
      write_failed = true;
    }
    check(write_failed, "unicast status error was ignored");
    servo.get();
    bus->close();
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
