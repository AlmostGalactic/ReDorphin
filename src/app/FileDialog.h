#pragma once

#include <filesystem>
#include <string>
#include <vector>

namespace rd {

// A small in-app file browser, so the editor needs no platform dialog library.
class FileDialog {
public:
    enum class Mode { Open, Save, Folder };

    void open(Mode mode, std::string title, std::string extension, std::filesystem::path start = {});
    // Draws the dialog if it is open; returns true once, on the frame the user confirms.
    bool draw();
    const std::filesystem::path &result() const { return mResult; }
    bool isOpen() const { return mOpen; }

private:
    void refresh();

    Mode mMode = Mode::Open;
    std::string mTitle;
    std::string mExtension;
    std::filesystem::path mDir;
    std::filesystem::path mResult;
    std::vector<std::filesystem::directory_entry> mEntries;
    char mName[260] = {};
    bool mOpen = false;
    bool mRequestPopup = false;
    std::string mError;
};

} // namespace rd
