#include "aze_balance_controller/laws/balance_law.hpp"
#include "aze_balance_controller/laws/pid_law.hpp"

namespace aze_balance_controller
{

std::unique_ptr<BalanceLaw> make_law(const std::string & name)
{
  if (name == "pid") {
    return std::make_unique<PidLaw>();
  }
  // if (name == "lqr") return std::make_unique<LqrLaw>();
  return nullptr;
}

}  // namespace aze_balance_controller
