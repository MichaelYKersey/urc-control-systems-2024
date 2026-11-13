#include "propulsion_controller.hpp"
#include <array>
#include <drivetrain_math.hpp>
#include <libhal-actuator/smart_servo/rmd/mc_x_v2.hpp>
#include <libhal-exceptions/control.hpp>
#include <libhal-util/serial.hpp>
#include <libhal-util/steady_clock.hpp>
#include <libhal/error.hpp>
#include <libhal/pointers.hpp>
#include <resource_list.hpp>

namespace sjsu::drive {
void application()
{
  auto clock = resources::clock();
  auto console = resources::console();
  hal::print(*console, "app starting\n");
  std::array steer_motors = { resources::front_left_steer(),
                              resources::front_right_steer(),
                              resources::back_left_steer(),
                              resources::back_right_steer() };
  std::array prop_motors = { resources::front_left_prop(),
                             resources::front_right_prop(),
                             resources::back_left_prop(),
                             resources::back_right_prop() };
  while (true) {
    for (unsigned int i = 0; i < steer_motors.size(); i++) {
      try {
        steer_motors[i]->stop();
      } catch (hal::operation_not_supported e) {
        hal::print<64>(*console,
                       "steer[%d], operation_not_supported: %d\n",
                       i,
                       e.error_code());
      } catch (hal::timed_out e) {
        hal::print<64>(
          *console, "steer[%d], timed_out: %d\n", i, e.error_code());
      } catch (hal::exception e) {
        hal::print<64>(
          *console, "steer[%d], error code: %d\n", i, e.error_code());
      }
    }
    for (unsigned int i = 0; i < prop_motors.size(); i++) {
      try {
        prop_motors[i]->stop();
      } catch (hal::exception e) {
        hal::print<64>(
          *console, "prop[%d], error code: %d\n", i, e.error_code());
      }
    }
    hal::delay(*clock, 250ms);
  }
}
}  // namespace sjsu::drive
