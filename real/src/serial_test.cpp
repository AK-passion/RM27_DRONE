// 显示飞控状态回传。serial.test_receive_only 为 true 时只接收。
#include "tools/config.hpp"
#include "tools/telemetry.hpp"
#include "io/serial/serial.hpp"

#include <chrono>
#include <exception>
#include <iomanip>
#include <iostream>

#include <yaml-cpp/yaml.h>

int main(int argc, char **argv)
{
  if (argc != 2) {
    std::cerr << "Usage: serial_test MAIN_YAML\n";
    return 1;
  }

  try {
    const auto config = tools::load(argv[1]);
    const auto settings = config["serial"];
    const bool receive_only = rm_drone::get(settings, "test_receive_only", false);
    io::Serial serial(tools::read<std::string>(settings, "device"),
      tools::read<int>(settings, "baud"));

    tools::Telemetry telemetry(rm_drone::get(config, "debug", false), "serial_test");
    std::size_t received = 0;
    auto next_send = std::chrono::steady_clock::now();

    std::cout << "receive_time_ns,sample_timestamp_ns,vx_ned,vy_ned,vz_ned,z_ned,"
                 "qw,qx,qy,qz,px4_flags\n";
    std::cout << std::setprecision(9);
    while (true) {
      const auto now = std::chrono::steady_clock::now();
      if (!receive_only && now >= next_send) {
        serial.send(io::TxPacket{});  // 只声明 Alive，Control 始终为 0。
        next_send = now + std::chrono::seconds(1);
      }
      const auto batch = serial.read_state();
      for (const auto &packet : batch.packets) {
        std::cout << batch.received_at_ns << ',' << packet.sample_timestamp_ns;
        for (float component : packet.velocity_ned_m_s) std::cout << ',' << component;
        std::cout << ',' << packet.position_z_ned_m;
        for (float component : packet.ned_from_body_wxyz) std::cout << ',' << component;
        std::cout << ',' << static_cast<unsigned>(packet.px4_flags) << '\n';
      }
      received += batch.packets.size();
      if (telemetry.enabled() && !batch.packets.empty()) {
        const auto &packet = batch.packets.back();
        telemetry.publish({}, {{"接收包数", static_cast<double>(received)},
          {"vx / m/s", packet.velocity_ned_m_s[0]},
          {"vy / m/s", packet.velocity_ned_m_s[1]},
          {"vz / m/s", packet.velocity_ned_m_s[2]},
          {"z NED / m（向下为正）", packet.position_z_ned_m},
          {"接收状态位", static_cast<double>(packet.px4_flags)}});
      }
      std::cout.flush();
    }
  } catch (const std::exception &error) {
    std::cerr << "serial_test: " << error.what() << '\n';
    return 1;
  }
}
