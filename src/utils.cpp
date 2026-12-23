#include <utils.h>
#include <chrono>

std::string colouredString(std::string str, std::string colour, std::string option)
{
  const double time_now = std::chrono::duration<double>(
      std::chrono::system_clock::now().time_since_epoch()).count();
  std::string time_string = std::to_string(time_now);
  return "[" + time_string + "]: " + option + colour + str + RESET;
}
