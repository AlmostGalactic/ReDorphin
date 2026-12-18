#include "FileDialog.h"

#include <imgui.h>

#include <algorithm>
#include <cctype>
#include <cstring>

namespace fs = std::filesystem;

namespace rd {

namespace {

// `list` holds one extension or several separated by ';'.
bool hasExtension(const fs::path &p, const std::string &list)
{
    std::string ext = p.extension().string();
    std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) { return char(std::tolower(c)); });
    size_t start = 0;
    while (start <= list.size()) {
        size_t end = list.find(';', start);
        if (end == std::string::npos)
            end = list.size();
        if (list.compare(start, end - start, ext) == 0)
            return true;
        start = end + 1;
    }
    return false;
}

} // namespace

void FileDialog::open(Mode mode, std::string title, std::string extension, fs::path start)
{
    mMode = mode;
    mTitle = std::move(title);
    mExtension = std::move(extension);
    std::error_code ec;
    if (start.empty())
        start = mDir.empty() ? fs::current_path(ec) : mDir;
    if (fs::is_directory(start, ec)) {
        mDir = start;
        mName[0] = 0;
    } else {
        mDir = start.parent_path().empty() ? fs::current_path(ec) : start.parent_path();
        std::string name = start.filename().string();
        std::snprintf(mName, sizeof(mName), "%s", name.c_str());
    }
    mOpen = true;
    mRequestPopup = true;
    mError.clear();
    refresh();
}

void FileDialog::refresh()
{
    mEntries.clear();
    std::error_code ec;
    for (fs::directory_iterator it(mDir, fs::directory_options::skip_permission_denied, ec), end; !ec && it != end;
         it.increment(ec)) {
        const fs::directory_entry &e = *it;
        std::string name = e.path().filename().string();
        if (name.empty() || name[0] == '.')
            continue;
        bool dir = e.is_directory(ec);
        if (dir || (mMode != Mode::Folder && (mExtension.empty() || hasExtension(e.path(), mExtension))))
            mEntries.push_back(e);
    }
    std::sort(mEntries.begin(), mEntries.end(), [](const fs::directory_entry &a, const fs::directory_entry &b) {
        std::error_code e1, e2;
        bool da = a.is_directory(e1), db = b.is_directory(e2);
        if (da != db)
            return da;
        return a.path().filename().string() < b.path().filename().string();
    });
}

bool FileDialog::draw()
{
    if (!mOpen)
        return false;
    if (mRequestPopup) {
        ImGui::OpenPopup(mTitle.c_str());
        mRequestPopup = false;
    }
    bool confirmed = false;
    ImGui::SetNextWindowSize(ImVec2(ImGui::GetFontSize() * 42.0f, ImGui::GetFontSize() * 30.0f), ImGuiCond_Appearing);
    if (ImGui::BeginPopupModal(mTitle.c_str(), &mOpen)) {
        if (ImGui::Button("Up") && mDir.has_parent_path() && mDir.parent_path() != mDir) {
            mDir = mDir.parent_path();
            refresh();
        }
        ImGui::SameLine();
        ImGui::TextUnformatted(mDir.string().c_str());

#ifdef _WIN32
        ImGui::SameLine(ImGui::GetContentRegionAvail().x - 140.0f);
        ImGui::SetNextItemWidth(140.0f);
        if (ImGui::BeginCombo("##drive", "Drive")) {
            for (char d = 'A'; d <= 'Z'; ++d) {
                std::string root = std::string(1, d) + ":\\";
                std::error_code ec;
                if (fs::exists(root, ec) && ImGui::Selectable(root.c_str())) {
                    mDir = root;
                    refresh();
                }
            }
            ImGui::EndCombo();
        }
#endif

        float footer = ImGui::GetFrameHeightWithSpacing() * 2.2f;
        if (ImGui::BeginChild("entries", ImVec2(0, -footer), ImGuiChildFlags_Borders)) {
            fs::path enter;
            for (const fs::directory_entry &e : mEntries) {
                std::error_code ec;
                bool dir = e.is_directory(ec);
                std::string name = e.path().filename().string();
                std::string label = (dir ? "[ ] " : "    ") + name;
                bool selected = !dir && name == mName;
                if (ImGui::Selectable(label.c_str(), selected, ImGuiSelectableFlags_AllowDoubleClick)) {
                    if (dir && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)) {
                        enter = e.path();
                    } else if (!dir) {
                        std::snprintf(mName, sizeof(mName), "%s", name.c_str());
                        if (ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left) && mMode == Mode::Open) {
                            mResult = e.path();
                            confirmed = true;
                        }
                    } else if (mMode == Mode::Folder) {
                        std::snprintf(mName, sizeof(mName), "%s", name.c_str());
                    }
                }
            }
            if (!enter.empty()) {
                mDir = enter;
                mName[0] = 0;
                refresh();
            }
        }
        ImGui::EndChild();

        if (mMode != Mode::Folder) {
            ImGui::SetNextItemWidth(-ImGui::CalcTextSize("Cancel").x * 4.0f);
            bool enter = ImGui::InputText("##name", mName, sizeof(mName), ImGuiInputTextFlags_EnterReturnsTrue);
            ImGui::SameLine();
            const char *verb = mMode == Mode::Open ? "Open" : "Save";
            if ((ImGui::Button(verb) || enter) && mName[0]) {
                fs::path p = mDir / mName;
                if (!mExtension.empty() && !hasExtension(p, mExtension))
                    p += mExtension.substr(0, mExtension.find(';'));
                std::error_code ec;
                if (mMode == Mode::Open && !fs::exists(p, ec)) {
                    mError = "No such file";
                } else {
                    mResult = p;
                    confirmed = true;
                }
            }
        } else {
            if (ImGui::Button("Use this folder")) {
                mResult = mName[0] ? mDir / mName : mDir;
                confirmed = true;
            }
        }
        ImGui::SameLine();
        if (ImGui::Button("Cancel"))
            mOpen = false;
        if (!mError.empty()) {
            ImGui::SameLine();
            ImGui::TextColored(ImVec4(1, 0.45f, 0.4f, 1), "%s", mError.c_str());
        }
        if (confirmed)
            mOpen = false;
        if (!mOpen)
            ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
    }
    return confirmed;
}

} // namespace rd
