#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace weg_lio {
// A fixed range keeps accumulated scans consistent despite bright retroreflectors.
inline std::uint32_t jetColor(float intensity) {
  const float t = std::isfinite(intensity) ? std::clamp(intensity / 150.0f, 0.0f, 1.0f) : 0.0f;
  const auto channel = [t](float center) {
    const float value = std::clamp(1.5f - std::abs(4.0f * t - center), 0.0f, 1.0f);
    return static_cast<std::uint32_t>(255.0f * value + 0.5f);
  };
  return (channel(3) << 16) | (channel(2) << 8) | channel(1);
}
}  // namespace weg_lio
