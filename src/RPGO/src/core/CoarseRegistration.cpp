#include "rpgo/core/CoarseRegistration.hpp"
#include <stdexcept>

namespace rpgo {

std::unique_ptr<CoarseRegistration> makeCoarseRegistration(const RegistrationSettings &settings) {
  const auto &method = settings.coarse_registration_method;
  if (method == "none")
    return nullptr;
  if (method == "kiss_matcher")
    return std::make_unique<KissMatcherCoarseRegistration>();
  throw std::invalid_argument("coarse_registration_method must be none or kiss_matcher");
}

} // namespace rpgo
