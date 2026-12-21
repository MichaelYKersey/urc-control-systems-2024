#include <drivetrain.hpp>
#include <drivetrain_math.hpp>
#include <libhal-util/serial.hpp>
#include <libhal-util/steady_clock.hpp>
#include <libhal/steady_clock.hpp>
#include <resource_list.hpp>
#include <serial_commands.hpp>
#include <time_util.hpp>

using namespace sjsu::drivers::time_util;

namespace sjsu::drive {
void application()
{
  using namespace std::chrono_literals;

  auto led = resources::status_led();
  auto clock = resources::clock();
  auto console = resources::console();
  hal::print(*console, "\nappstart\n");

  std::array cmd_defs = {
    drivers::serial_commands::def{
      .m_prefix = "set-vel",
      .m_callback =
        [&](auto params) {
          if (params.size() != 3) {
            throw hal::argument_out_of_domain(nullptr);
          }
          float x = drivers::serial_commands::parse_float(params[0]);
          float y = drivers::serial_commands::parse_float(params[1]);
          float w = drivers::serial_commands::parse_float(params[2]);
          hal::print<32>(*console, "Set vel: %f,%f,%f\n", x, y, w);
        },
    },
    drivers::serial_commands::def{
      .m_prefix = "hard-home",
      .m_callback =
        [&](auto params) {
          if (params.size() != 0) {
            throw hal::argument_out_of_domain(nullptr);
          }
          hal::print(*console, "Homing\n");
        },
    },
    drivers::serial_commands::def{
      .m_prefix = "print-actual-states",
      .m_callback =
        [&](auto params) {
          if (params.size() != 0) {
            throw hal::argument_out_of_domain(nullptr);
          }
          hal::print(*console, "Actual States\n");
        },
    },
    drivers::serial_commands::def{
      .m_prefix = "print-target-states",
      .m_callback =
        [&](auto params) {
          if (params.size() != 0) {
            throw hal::argument_out_of_domain(nullptr);
          }
          hal::print(*console, "Target States\n");
        },
    }
  };

  drivers::serial_commands::handler cmd{ console };

  while (true) {
    try {
      cmd.handle(cmd_defs);
    } catch (hal::exception const& e) {
      switch (e.error_code()) {
        case std::errc::argument_out_of_domain:
          hal::print(*console, "Error: invalid argument length or type\n");
          break;
        default:
          hal::print<32>(*console, "Error code: %d\n", e.error_code());
          break;
      }
    }
  }
}
}  // namespace sjsu::drive
