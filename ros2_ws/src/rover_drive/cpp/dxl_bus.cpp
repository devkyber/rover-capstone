#include "dxl_protocol.hpp"

#include <asm/ioctls.h>
#include <asm/termbits.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstring>

namespace rover_drive
{
namespace
{
using Clock = std::chrono::steady_clock;
using Deadline = Clock::time_point;

// The Python SDK budgets two USB latency windows of 16 ms, 2 ms of margin,
// and ten wire bits per expected byte. poll() waits without spinning a CPU.
constexpr double usb_margin_s = 0.034;
constexpr int tx_fail = -1001, rx_fail = -1002, rx_timeout = -3001, rx_corrupt = -3002;

class DxlBus final : public Bus
{
public:
  DxlBus(const std::string & port, int baud) : baud_(baud)
  {
    fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0) {
      throw BusError("cannot open " + port + ": " + std::strerror(errno));
    }
    // The U2D2's 4.5 Mbps needs the same Linux arbitrary-baud interface as pyserial.
    termios2 config{};
    if (baud_ <= 0 || ioctl(fd_, TCGETS2, &config) < 0) {
      close_noexcept();
      throw BusError("cannot set " + port + " to " + std::to_string(baud_) + " baud");
    }
    config.c_iflag = 0;
    config.c_oflag = 0;
    config.c_lflag = 0;
    config.c_cflag = BOTHER | CS8 | CREAD | CLOCAL;
    config.c_ispeed = config.c_ospeed = static_cast<unsigned>(baud_);
    config.c_cc[VMIN] = config.c_cc[VTIME] = 0;
    if (ioctl(fd_, TCSETS2, &config) < 0 || ioctl(fd_, TCGETS2, &config) < 0 ||
      config.c_ispeed != static_cast<unsigned>(baud_) || config.c_ospeed != static_cast<unsigned>(baud_))
    {
      close_noexcept();
      throw BusError("cannot set " + port + " to " + std::to_string(baud_) + " baud");
    }
  }

  ~DxlBus() override {close_noexcept();}

  void close() override
  {
    if (fd_ >= 0 && ::close(std::exchange(fd_, -1)) < 0) {
      throw BusError("close: " + std::string(std::strerror(errno)));
    }
  }

  std::optional<int> ping(int id) override
  {
    dxl::Status status{};
    if (transaction(id, dxl::ping, {}, 3, status) != 0) {
      return std::nullopt;
    }
    return dxl::read_le(status.data.data(), 2);
  }

  int read1(int id, int address) override
  {
    dxl::Bytes parameters;
    dxl::append_le(parameters, address, 2);
    dxl::append_le(parameters, 1, 2);
    dxl::Status status{};
    const int result = transaction(id, dxl::read, parameters, 1, status);
    if (result != 0) {
      const char * message = "Incorrect status packet!";
      switch (result) {
        case tx_fail: message = "Failed transmit instruction packet!"; break;
        case rx_fail: message = "Failed get status packet from device!"; break;
        case rx_timeout: message = "There is no status packet!"; break;
      }
      throw BusError("ID " + std::to_string(id) + ": read " + std::to_string(address) +
        " failed: [TxRxResult] " + message);
    }
    return status.data[0];
  }

  void write1(int id, int address, int value) override {write(id, address, value, 1);}
  void write4(int id, int address, int32_t value) override {write(id, address, value, 4);}

  void setup_reader(const MotorIds & ids) override
  {
    std::array<bool, max_motor_id + 1> seen{};
    for (int id : ids) {
      if (seen[id]) {
        throw BusError("ID " + std::to_string(id) + ": sync read addParam failed");
      }
      seen[id] = true;
    }
    read_ids_ = ids;
    read_packet_ = dxl::sync_read_packet(ids);
  }

  std::optional<BusState> read_state() override
  {
    if (read_ids_.empty() || !send(read_packet_)) {
      return std::nullopt;
    }
    const auto deadline = expiry((dxl::status_overhead + feedback_length) * read_ids_.size());
    BusState state{};
    for (int id : read_ids_) {
      dxl::Status status{};
      if (receive(id, feedback_length, deadline, status) != 0) {
        return std::nullopt;
      }
      const auto * data = status.data.data();
      state[id] = {dxl::read_signed(data, 2), dxl::read_signed(data + 2, 4), dxl::read_signed(data + 6, 4)};
    }
    return state;
  }

  bool sync_write4(int address, const Goals & goals) override
  {
    return send(dxl::sync_write_packet(address, goals));
  }

private:
  Deadline expiry(size_t bytes) const
  {
    return Clock::now() + std::chrono::duration_cast<Clock::duration>(
      std::chrono::duration<double>(usb_margin_s + 10.0 * bytes / baud_));
  }

  void close_noexcept() noexcept
  {
    if (fd_ >= 0) {
      ::close(std::exchange(fd_, -1));
    }
  }

  int wait(short events, Deadline deadline) const
  {
    while (Clock::now() < deadline) {
      const auto remaining = std::chrono::ceil<std::chrono::milliseconds>(deadline - Clock::now());
      pollfd request{fd_, events, 0};
      const int result = ::poll(&request, 1, std::max(0, static_cast<int>(remaining.count())));
      if (result < 0 && errno == EINTR) {
        continue;
      }
      if (result <= 0) {
        return result;
      }
      return request.revents & events ? 1 : -1;
    }
    return 0;
  }

  bool send(const dxl::Bytes & packet)
  {
    cursor_ = available_ = 0;
    if (ioctl(fd_, TCFLSH, TCIFLUSH) < 0) {
      return false;
    }
    const auto deadline = expiry(packet.size());
    size_t written = 0;
    while (written < packet.size()) {
      if (wait(POLLOUT, deadline) <= 0) {
        return false;
      }
      const auto count = ::write(fd_, packet.data() + written, packet.size() - written);
      if (count < 0 && errno != EINTR && errno != EAGAIN) {
        return false;
      }
      if (count > 0) {
        written += static_cast<size_t>(count);
      }
    }
    return true;
  }

  int byte(Deadline deadline)
  {
    while (cursor_ == available_) {
      const int ready = wait(POLLIN, deadline);
      if (ready <= 0) {
        return ready == 0 ? rx_timeout : rx_fail;
      }
      const auto count = ::read(fd_, rx_.data(), rx_.size());
      if (count < 0 && (errno == EINTR || errno == EAGAIN)) {
        continue;
      }
      if (count <= 0) {
        return rx_fail;
      }
      cursor_ = 0;
      available_ = static_cast<size_t>(count);
    }
    return rx_[cursor_++];
  }

  int receive(int id, size_t length, Deadline deadline, dxl::Status & status)
  {
    std::array<uint8_t, dxl::max_status_length> frame{};
    uint32_t marker = 0;
    while (Clock::now() < deadline) {
      const int next = byte(deadline);
      if (next < 0) {
        return next;
      }
      marker = (marker << 8) | static_cast<unsigned>(next);
      if (marker != 0xfffffd00u) {
        continue;
      }
      std::copy(dxl::header.begin(), dxl::header.end(), frame.begin());
      size_t end = dxl::prefix_length;
      for (size_t i = dxl::header.size(); i < end; ++i) {
        const int value = byte(deadline);
        if (value < 0) {
          return value == rx_timeout ? rx_corrupt : value;
        }
        frame[i] = static_cast<uint8_t>(value);
        if (i + 1 == dxl::prefix_length) {
          end += dxl::read_le(frame.data() + 5, 2);
          if (end < dxl::status_overhead || end > frame.size()) {
            return rx_corrupt;
          }
        }
      }
      const auto decoded = dxl::decode(frame.data(), end);
      if (!decoded) {
        return rx_corrupt;
      }
      if (decoded->id == id) {
        status = *decoded;
        return status.size == length ? 0 : rx_corrupt;
      }
    }
    return rx_timeout;
  }

  int transaction(int id, uint8_t instruction, const dxl::Bytes & parameters, size_t response, dxl::Status & status)
  {
    if (!send(dxl::packet(static_cast<uint8_t>(id), instruction, parameters))) {
      return tx_fail;
    }
    return receive(id, response, expiry(dxl::status_overhead + response), status);
  }

  void write(int id, int address, int32_t value, size_t length)
  {
    dxl::Bytes parameters;
    dxl::append_le(parameters, address, 2);
    dxl::append_le(parameters, static_cast<uint32_t>(value), length);
    dxl::Status status{};
    const int result = transaction(id, dxl::write, parameters, 0, status);
    if (result != 0 || status.error != 0) {
      throw BusError("ID " + std::to_string(id) + ": write " + std::to_string(address) + "=" +
        std::to_string(value) + " failed (comm " + std::to_string(result) +
        ", err " + std::to_string(status.error) + ")");
    }
  }

  int fd_{-1};
  int baud_;
  MotorIds read_ids_;
  dxl::Bytes read_packet_;
  std::array<uint8_t, 256> rx_{};
  size_t cursor_{}, available_{};
};
}  // namespace

std::unique_ptr<Bus> make_dxl_bus(const std::string & port, int baud)
{
  return std::make_unique<DxlBus>(port, baud);
}
}  // namespace rover_drive
