#include <can_util.hpp>
#include <libhal-armcortex/dwt_counter.hpp>
#include <libhal-armcortex/startup.hpp>
#include <libhal-armcortex/system_control.hpp>
#include <libhal-util/serial.hpp>
#include <libhal-util/steady_clock.hpp>
#include <libhal/can.hpp>
#include <libhal/serial.hpp>
#include <libhal/units.hpp>
#include <resource_list.hpp>

namespace sjsu::drive {

void print_received_messages(hal::can_transceiver& can,
                             hal::serial& console,
                             std::size_t& current_pos)
{
  while (current_pos != can.receive_cursor()) {
    drivers::can_util::print_can_message(console,
                                         can.receive_buffer()[current_pos]);
    current_pos = (current_pos + 1) % can.receive_buffer().size();
  }
}

void application()
{
  using namespace std::chrono_literals;
  auto console = resources::console();
  auto clock = resources::clock();
  auto can = resources::can_transceiver();
  auto current_pos = can->receive_cursor();
  auto can_transceiver = resources::can_transceiver();
  hal::print(*console, "Waiting For CAN messages\n");

  for (hal::u16 id = 0x141; id <= 0x160; id++) {
    hal::can_message msg = {
      .id = id,
      .length = 8,
      .payload = { 0x90, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 }
    };
    can_transceiver->send(msg);
    print_received_messages(*can, *console, current_pos);
    hal::delay(*clock, 1ms);
  }
  while (true) {
    print_received_messages(*can, *console, current_pos);
  }
}
}  // namespace sjsu::drive
