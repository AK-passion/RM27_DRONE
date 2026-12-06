// 中文导读（serial_test）：串口联调入口，显示回传并发送测试包。
// 通信联调入口：显示飞控回传数据，同时发送循环测试值；实际请求标志见 send 调用。
#include "tools/config.hpp"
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
    io::Serial serial(tools::read<std::string>(settings, "device"), tools::read<int>(settings, "baud"));

    int sequence = 1;
    auto next_send = std::chrono::steady_clock::now();

    std::cout << "receive_time_ns,gx_rad_s,gy_rad_s,gz_rad_s,ax_m_s2,ay_m_s2,az_m_s2,qw,qx,qy,qz,status_flags\n";
    std::cout << std::setprecision(9);
    while (true) {
      const auto now = std::chrono::steady_clock::now();
      if (now >= next_send) {
        const auto value = static_cast<float>(sequence);
        // No validity or flight request bits are set during bench tests.
        serial.send(io::TxPacket{value, value, value, 0.0f, 0});
        std::cerr << "Sent AK: vx=" << sequence << ", vy=" << sequence
                  << ", vz=" << sequence << ", yaw=0, flags=0" << '\n';
        sequence = sequence == 10 ? 1 : sequence + 1;
        next_send = now + std::chrono::seconds(1);
      }
      const auto batch = serial.read_imu();
      for (const auto &packet : batch.packets) {
        std::cout << batch.received_at_ns;
        for (float component : packet.angular_velocity_rad_s) std::cout << ',' << component;
        for (float component : packet.specific_force_m_s2) std::cout << ',' << component;
        for (float component : packet.world_from_body_wxyz) std::cout << ',' << component;
        std::cout << ',' << static_cast<unsigned>(packet.status_flags) << '\n';
      }
      std::cout.flush();
    }
  } catch (const std::exception &error) {
    std::cerr << "serial_test: " << error.what() << '\n';
    return 1;
  }
}
