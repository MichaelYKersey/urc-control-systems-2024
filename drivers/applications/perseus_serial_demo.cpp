#include <can_util.hpp>
#include <chrono>
#include <libhal-armcortex/dwt_counter.hpp>
#include <libhal-armcortex/startup.hpp>
#include <libhal-armcortex/system_control.hpp>
#include <libhal-util/serial.hpp>
#include <libhal-util/steady_clock.hpp>
#include <libhal/units.hpp>
#include <perseus_bldc.hpp>
#include <resource_list.hpp>
#include <serial_commands.hpp>

namespace sjsu::drivers {

using command_def = drivers::serial_commands::def;

void application()
{
  bool poll_read = false;
  hal::u64 dead_line = 0;
  auto console = resources::console();
  hal::print(*console, "App Start\n");
  auto clock = resources::clock();
  auto can = resources::can_transceiver();
  perseus_bldc perseus(can, clock, 0x130);
  hal::print(*console, "Motor Made\n");

  std::array cmd_defs = {
    command_def{
      "toggle_per_read",
      [&](auto params) {
        if (params.size() != 0) {
          hal::print(*console, "Waaaa!!!\n");
          throw hal::argument_out_of_domain(nullptr);
        }
        hal::print(*console, "FLIP!!!\n");
        poll_read = !poll_read;
      },
    },
    command_def{
      "power",
      [&](auto params) {
        if (params.size() != 1) {
          throw hal::argument_out_of_domain(nullptr);
        }
        float p1 = drivers::serial_commands::parse_float(params[0]);
        p1 = std::clamp(p1, -0.9f, 0.9f);
        perseus.set_power(p1);
      },
    },
    command_def{
      "read_pos",
      [&](auto params) {
        if (params.size() != 0) {
          throw hal::argument_out_of_domain(nullptr);
        }
        hal::print<64>(*console, "Postion:%f\n", perseus.get_position());
      },
    },
    command_def{
      "home",
      [&](auto params) {
        if (params.size() != 0) {
          throw hal::argument_out_of_domain(nullptr);
        }
        perseus.home();
      },
    },
    command_def{
      "is_homing",
      [&](auto params) {
        if (params.size() != 0) {
          throw hal::argument_out_of_domain(nullptr);
        }
        hal::print<64>(*console, "Is Homing::%d\n", perseus.is_homing());
      },
    },
    command_def{
      "set_pos_target",
      [&](auto params) {
        if (params.size() != 1) {
          throw hal::argument_out_of_domain(nullptr);
        }
        float p1 = drivers::serial_commands::parse_float(params[0]);
        perseus.set_target_position(p1);
      },
    },
  };
  drivers::serial_commands::handler cmd(console);

  hal::degrees last_reading = 0;
  while (true) {
    try {
      cmd.handle(cmd_defs);
    } catch (hal::exception e) {
      switch (e.error_code()) {
        case std::errc::argument_out_of_domain:
          hal::print(*console, "Error: invalid argument length or type\n");
          break;
        default:
          hal::print<32>(*console, "Error code: %d\n", e.error_code());
          break;
      }
    }
    if (clock->uptime() > dead_line) {
      if (poll_read) {
        auto cur_reading = perseus.get_position();
        hal::print<64>(*console, "reading periodic: %f\n", cur_reading);
        if (cur_reading < last_reading) {
          hal::print(
            *console,
            "=================================================================="
            "=================================================================="
            "=================================================================="
            "=================================================================="
            "================================================================="
            "\n");
          perseus.set_power(0);
          poll_read = false;
        }
        last_reading = cur_reading;
      }
      dead_line = hal::future_deadline(*clock, 750ms);
    }
  }
}
}  // namespace sjsu::drivers
