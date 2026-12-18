#include <dice/save_dialog.hpp>

#define GLFW_EXPOSE_NATIVE_WIN32
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#include <GLFW/glfw3native.h>
#include <commdlg.h>

#include <algorithm>
#include <stdexcept>
#include <vector>

namespace dice {
std::filesystem::path chooseCsvPath(GLFWwindow* owner, const std::filesystem::path& suggested) {
    std::vector<wchar_t> filename(32768);
    const auto name = suggested.filename().wstring();
    if (name.size() >= filename.size())
        throw std::length_error("CSV filename too long");
    std::copy(name.begin(), name.end(), filename.begin());
    OPENFILENAMEW dialog{};
    dialog.lStructSize = sizeof(dialog);
    dialog.hwndOwner = glfwGetWin32Window(owner);
    dialog.lpstrTitle = L"Save dice results as a new CSV file";
    dialog.lpstrFile = filename.data();
    dialog.nMaxFile = static_cast<DWORD>(filename.size());
    dialog.lpstrFilter = L"CSV files (*.csv)\0*.csv\0";
    dialog.lpstrDefExt = L"csv";
    dialog.Flags = OFN_EXPLORER | OFN_PATHMUSTEXIST | OFN_NOCHANGEDIR |
                   OFN_HIDEREADONLY | OFN_NOTESTFILECREATE;
    if (GetSaveFileNameW(&dialog))
        return filename.data();
    if (CommDlgExtendedError())
        throw std::runtime_error("Unable to open the Windows Save As dialog");
    return {};
}
} // namespace dice
