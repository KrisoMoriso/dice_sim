#pragma once

#include <filesystem>

struct GLFWwindow;

namespace dice {
// An empty path means that the user cancelled the dialog.
std::filesystem::path chooseCsvPath(GLFWwindow* owner, const std::filesystem::path& suggested);
}
