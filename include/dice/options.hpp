#pragma once

#include <dice/physics.hpp>

#include <charconv>
#include <string_view>

namespace dice {

// Whole MPa. Zero is the point-contact reference used by older experiments.
inline bool parseCornerModulus(std::string_view text, Tray& tray) {
    unsigned value = 0;
    const auto end = text.data() + text.size();
    const auto [ptr, error] = std::from_chars(text.data(), end, value);
    if (error != std::errc{} || ptr != end || value > 100000)
        return false;
    tray.cornerModulus = value * 1e6;
    return true;
}

inline bool parseSpeed(std::string_view text, double& speed) {
    double value = 0;
    const auto end = text.data() + text.size();
    const auto [ptr, error] = std::from_chars(text.data(), end, value);
    if (error != std::errc{} || ptr != end || !(value >= 1 && value <= 10))
        return false;
    speed = value;
    return true;
}

// Keep at least half the face width flat for pips and stable face readings.
inline bool parseRadius(std::string_view millimetres, Cube& cube) {
    double value = 0;
    const auto end = millimetres.data() + millimetres.size();
    const auto [ptr, error] = std::from_chars(millimetres.data(), end, value);
    if (error != std::errc{} || ptr != end || !(value >= 0 && value <= cube.side * 250))
        return false;
    cube.radius = value / 1000;
    return true;
}

} // namespace dice
