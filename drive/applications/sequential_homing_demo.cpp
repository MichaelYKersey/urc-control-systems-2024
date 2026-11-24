#include <array>
#include <drivetrain_math.hpp>
#include <libhal-exceptions/control.hpp>
#include <libhal-util/serial.hpp>
#include <libhal-util/steady_clock.hpp>
#include <libhal/error.hpp>
#include <libhal/pointers.hpp>
#include <resource_list.hpp>
#include <swerve_module.hpp>

namespace sjsu::drive {
void application()
{
  using namespace std::chrono_literals;

  auto clock = resources::clock();
  auto console = resources::console();
  try {
    // auto swerve_modules_ptr = resources::swerve_modules();
    // auto& swerve_modules = *swerve_modules_ptr;
    std::array<hal::v5::strong_ptr<swerve_module>, 1> swerve_modules = {
      resources::front_left_swerve_module()
    };
    hal::print(*console, "modules defined\n");
    hal::print(*console, "starting homing!\n");
    for (uint8_t i = 0; i < module_count; i++) {
      try {
        swerve_modules.at(i)->hard_home();
        hal::print<64>(*console, "Homed wheel: %d\n", i);
        // swerve_modules->at(i)->set_target_state(swerve_module_state(0, 0));
      } catch (hal::exception e) {
        hal::print<64>(
          *console, "Wheel %d throwing error %d\n", i, e.error_code());
        throw;
      }
    }
  } catch (hal::exception e) {
    hal::print<128>(*console, "Exception code %d\n", e.error_code());
  }
}
}  // namespace sjsu::drive
