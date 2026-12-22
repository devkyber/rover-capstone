#include "drive_messages.hpp"
#include "dxl_protocol.hpp"

#include <cstdlib>
#include <iostream>
#include <sstream>

namespace
{
using namespace rover_drive;

struct Fixture
{
  double now{1.0};
  int64_t stamp{};
  BusState feedback{};
  std::vector<std::string> writes;
  std::string fault;
};

class TraceBus final : public Bus
{
public:
  TraceBus(Fixture & fixture, const MotorIds & drive, const MotorIds & steer, bool sim)
  : fixture_(fixture), drive_(drive)
  {
    if (sim) {
      sim_ = make_sim_bus(drive, steer, [&fixture]() {return fixture.now;});
    }
  }

  void close() override {fixture_.writes.push_back("close");}

  std::optional<int> ping(int id) override
  {
    return sim_ ? sim_->ping(id) :
      std::optional<int>{std::find(drive_.begin(), drive_.end(), id) != drive_.end() ? 1020 : 1040};
  }

  int read1(int id, int address) override
  {
    return sim_ ? sim_->read1(id, address) : (address == operating_mode ? mode_[id] : 0);
  }

  void write1(int id, int address, int value) override
  {
    record("write1", address, id, value);
    if (address == torque_enable && id == drive_.front() && fixture_.fault == "release") {
      throw BusError("torque failure");
    }
    if (address == operating_mode) {
      mode_[id] = value;
    }
    if (sim_) {
      sim_->write1(id, address, value);
    }
  }

  void write4(int id, int address, int32_t value) override
  {
    record("write4", address, id, value);
    if (address == goal_position && fixture_.fault == "write4:" + std::to_string(id)) {
      throw BusError("steering write failure");
    }
    if (sim_) {
      sim_->write4(id, address, value);
    }
  }

  void setup_reader(const MotorIds & ids) override
  {
    if (sim_) {
      sim_->setup_reader(ids);
    }
  }

  std::optional<BusState> read_state() override
  {
    if (fixture_.fault == "read") {
      return std::nullopt;
    }
    return sim_ ? sim_->read_state() : std::optional<BusState>{fixture_.feedback};
  }

  bool sync_write4(int address, const Goals & goals) override
  {
    std::ostringstream entry;
    entry << "sync " << address;
    bool moving = false;
    for (const auto & [id, value] : goals) {
      entry << ' ' << id << ' ' << value;
      moving = moving || value != 0;
    }
    fixture_.writes.push_back(entry.str());
    if ((address == goal_position && fixture_.fault == "steer") ||
      (address == goal_velocity && ((moving && fixture_.fault == "drive") || fixture_.fault == "release")))
    {
      return false;
    }
    return !sim_ || sim_->sync_write4(address, goals);
  }

private:
  void record(const char * op, int address, int id, int32_t value)
  {
    fixture_.writes.push_back(std::string(op) + ' ' + std::to_string(address) + ' ' +
      std::to_string(id) + ' ' + std::to_string(value));
  }

  Fixture & fixture_;
  MotorIds drive_;
  std::array<int, max_motor_id + 1> mode_{};
  std::unique_ptr<Bus> sim_;
};

void print_snapshot(const DriveStatus & status, const std::optional<WheelReadings> & readings,
  const Fixture & fixture)
{
  nlohmann::json wheels = nullptr;
  if (readings) {
    wheels = nlohmann::json::array();
    for (const auto & w : *readings) {
      for (double value : {w.steer, w.steer_rate, w.wheel_rate,
        static_cast<double>(w.drive_current), static_cast<double>(w.steer_current)})
      {
        wheels.push_back(value);
      }
    }
  }
  const auto snapshot = nlohmann::json::array({status_message(status), std::move(wheels), fixture.writes});
  std::cout << snapshot.dump() << '\n';
}

void protocol_checks()
{
  using namespace rover_drive::dxl;
  const auto require = [](bool success) {
      if (!success) {
        throw std::runtime_error("DYNAMIXEL packet check failed");
      }
    };
  // Published ping, sync read and status examples, plus signed feedback and stuffing.
  require(packet(1, dxl::ping, {}) == Bytes{0xff, 0xff, 0xfd, 0x00, 1, 3, 0, 1, 0x19, 0x4e});
  require(packet(broadcast, sync_read, {0x84, 0, 4, 0, 1, 2}) ==
    Bytes{0xff, 0xff, 0xfd, 0, 0xfe, 9, 0, 0x82, 0x84, 0, 4, 0, 1, 2, 0xce, 0xfa});
  const Bytes position{0xff, 0xff, 0xfd, 0, 1, 8, 0, 0x55, 0, 0xa6, 0, 0, 0, 0x8c, 0xc0};
  const auto decoded = decode(position.data(), position.size());
  require(decoded && decoded->id == 1 && decoded->size == 4 && read_le(decoded->data.data(), 4) == 166);
  auto stuffed = packet(3, status, {0x80, 0xff, 0xff, 0xfd, 0xff, 0xff, 0xff});
  const auto report = decode(stuffed.data(), stuffed.size());
  require(report && report->error == 0x80 && report->size == 6 &&
    read_signed(report->data.data(), 2) == -1 && read_signed(report->data.data() + 2, 4) == -3);
  stuffed.back() ^= 1;
  require(!decode(stuffed.data(), stuffed.size()));
}
}  // namespace

int main()
{
  protocol_checks();
  DriveConfig config;
  auto & geometry = config.swerve;
  bool sim;
  // rover.yaml does not override outward_only; retain the Layer 0 default.
  if (!(std::cin >> sim >> config.align_on_startup >> geometry.radius >> geometry.max_drive_raw >>
    geometry.hold_speed >> geometry.deadband_deg >> geometry.asymmetric >> geometry.flip_axis >>
    config.nav_timeout_s >> config.teleop_timeout_s >> config.teleop_priority_s >> config.critical_cell_v >>
    config.critical_hold_s >> config.clear_cell_v >> config.clear_s >> config.current_lsb >>
    config.steer_profile_velocity >> config.steer_profile_accel))
  {
    return 1;
  }
  config.port = "sim";
  Fixture fixture;
  for (auto & wheel : geometry.wheels) {
    std::cin >> wheel.drive_id >> wheel.steer_id >> wheel.x >> wheel.y >> wheel.drive_sign >> wheel.steer_sign >>
      wheel.steer_zero >> wheel.steer_limit_deg >> wheel.offset >> wheel.steer_inward_limit_deg;
    fixture.feedback[wheel.steer_id].position = wheel.steer_zero;
  }
  std::map<std::string, uint64_t> readers;
  const auto make_drive = [&]() {
      return std::make_unique<Drive>(config, [&](const auto & drive_ids, const auto & steer_ids) {
        return std::make_unique<TraceBus>(fixture, drive_ids, steer_ids, sim);
      }, [&]() {return fixture.now;}, [&]() {return fixture.stamp;}, [](Level, const auto &) {});
    };
  auto owned_drive = make_drive();

  std::string op;
  size_t verified = 0;
  while (std::cin >> fixture.now >> op) {
    auto & drive = *owned_drive;
    fixture.stamp += 20000000;
    if (op == "wall") {
      std::cin >> fixture.stamp;
    } else if (op == "boot") {
      owned_drive = make_drive();
      for (int i = 0; i < 3; ++i) {
        owned_drive->cycle();
      }
      fixture.writes.clear();
    } else if (op == "verify") {
      bool face;
      std::string expected_source, command_source;
      std::cin >> face >> expected_source >> command_source;
      const Twist twist{0.1, 0.02, 0.0};
      drive.command(command_source == "nav" ? Source::nav : Source::teleop, twist, drive.input_generation());
      drive.cycle();
      const auto status = drive.status();
      if (status.inverted != face || status.flip_source != expected_source || !status.ready ||
        !status.wheel_write || !status.wheel_write->moving || !status.steering_blocked.empty())
      {
        throw std::runtime_error("face ordering/status failure at check " + std::to_string(verified));
      }
      Swerve oracle(config.swerve);
      oracle.set_startup_positions(fixture.feedback, config.align_on_startup);
      const auto expected = oracle.step(fixture.feedback, twist, face, false);
      const auto matches = [&](int address, const Goals & goals) {
          std::ostringstream row;
          row << "sync " << address;
          for (const auto & [id, value] : goals) {
            row << ' ' << id << ' ' << value;
          }
          return std::find(fixture.writes.begin(), fixture.writes.end(), row.str()) != fixture.writes.end();
        };
      if (!matches(goal_position, expected.steer) || !matches(goal_velocity, expected.drive)) {
        throw std::runtime_error("wrong wheel writes at check " + std::to_string(verified));
      }
      ++verified;
      fixture.writes.clear();
    } else if (op == "cycle") {
      const auto readings = drive.cycle();
      print_snapshot(drive.status(), readings, fixture);
      fixture.writes.clear();
    } else if (op == "status") {
      print_snapshot(drive.status(), std::nullopt, fixture);
      fixture.writes.clear();
    } else if (op == "cmd") {
      std::string reader, source, vx, vy, wz;
      std::cin >> reader >> source >> vx >> vy >> wz;
      const auto generation = reader == "current" ? drive.input_generation() : readers.at(reader);
      drive.command(source == "nav" ? Source::nav : Source::teleop,
        {std::stod(vx), std::stod(vy), std::stod(wz)}, generation);
    } else if (op == "remember") {
      std::string reader;
      std::cin >> reader;
      readers[reader] = drive.input_generation();
    } else if (op == "estop") {
      bool on;
      std::cin >> on;
      drive.set_estop(on);
    } else if (op == "restart") {
      owned_drive = make_drive();
      readers.clear();
    } else if (op == "correction") {
      bool inverted;
      std::string stamp;
      std::cin >> inverted >> stamp;
      if (stamp != "none") {
        drive.set_manual_inverted(inverted, std::stoll(stamp));
      }
    } else if (op == "face") {
      bool inverted;
      unsigned state;
      std::string stamp;
      std::cin >> inverted >> state >> stamp;
      drive.set_flip(inverted, static_cast<uint8_t>(state),
        stamp == "none" ? std::nullopt : std::optional<int64_t>{std::stoll(stamp)});
    } else if (op == "battery") {
      std::string payload;
      std::getline(std::cin, payload);
      const auto [voltage, fresh] = cell_voltage(payload);
      drive.update_battery(voltage, fresh);
    } else if (op == "feedback") {
      int id;
      std::cin >> id;
      auto & feedback = fixture.feedback[id];
      std::cin >> feedback.current >> feedback.velocity >> feedback.position;
    } else if (op == "fault") {
      std::cin >> fixture.fault;
    } else {
      throw std::invalid_argument("unknown trace event " + op);
    }
  }
  if (verified) {
    std::cout << "Verified " << verified << " face selections and moving wheel writes\n";
  }
}
