// Pulls the latest ReDorphin, rebuilds what changed and opens the editor.

#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>

#ifdef _WIN32
#define popen _popen
#define pclose _pclose
#endif

namespace fs = std::filesystem;

namespace {

std::string quote(const fs::path &p)
{
    return "\"" + p.string() + "\"";
}

int run(const std::string &cmd)
{
    std::cout.flush();
#ifdef _WIN32
    // cmd.exe strips the outer quotes of a line that starts with one.
    return std::system(("\"" + cmd + "\"").c_str());
#else
    return std::system(cmd.c_str());
#endif
}

std::string output(const std::string &cmd)
{
    std::string out;
#ifdef _WIN32
    FILE *f = popen(("\"" + cmd + " 2>nul\"").c_str(), "r");
#else
    FILE *f = popen((cmd + " 2>/dev/null").c_str(), "r");
#endif
    if (!f)
        return out;
    char buf[256];
    while (std::fgets(buf, sizeof buf, f))
        out += buf;
    pclose(f);
    while (!out.empty() && (out.back() == '\n' || out.back() == '\r'))
        out.pop_back();
    return out;
}

fs::path sourceDir(const char *argv0)
{
    fs::path here = fs::absolute(argv0).parent_path();
    for (fs::path p = here; !p.empty(); p = p.parent_path()) {
        if (fs::exists(p / "CMakeLists.txt") && fs::exists(p / "src" / "launcher"))
            return p;
        if (p == p.parent_path())
            break;
    }
    return REDORPHIN_SOURCE_DIR;
}

bool update(const fs::path &src)
{
    std::string git = "git -C " + quote(src);
    if (output(git + " rev-parse --is-inside-work-tree") != "true")
        return false;
    std::cout << "Checking for updates...\n";
    if (run(git + " fetch --quiet") != 0) {
        std::cout << "Could not reach GitHub, starting the version you have.\n";
        return false;
    }
    int behind = std::atoi(output(git + " rev-list --count HEAD..@{u}").c_str());
    if (behind == 0) {
        std::cout << "Up to date.\n";
        return false;
    }
    if (!output(git + " status --porcelain --untracked-files=no").empty()) {
        std::cout << behind << " update(s) available, but you have local changes, so they were not pulled.\n";
        return false;
    }
    std::cout << "Pulling " << behind << " update(s)...\n";
    return run(git + " pull --ff-only --quiet") == 0;
}

// Whether anything the editor is built from changed since the last build that went through.
bool stale(const fs::path &src, const fs::path &stamp)
{
    std::error_code ec;
    auto built = fs::last_write_time(stamp, ec);
    if (ec)
        return true;
    if (fs::last_write_time(src / "CMakeLists.txt", ec) > built)
        return true;
    for (const char *dir : {"src", "assets"})
        for (auto it = fs::recursive_directory_iterator(src / dir, ec); !ec && it != fs::recursive_directory_iterator();
             it.increment(ec))
            if (it->is_regular_file(ec) && it->last_write_time(ec) > built)
                return true;
    return false;
}

bool build(const fs::path &src, const fs::path &bin)
{
    if (!fs::exists(bin / "CMakeCache.txt")) {
        std::cout << "Setting up the build (first time only, this downloads the libraries)...\n";
        if (run("cmake -S " + quote(src) + " -B " + quote(bin) + " -DCMAKE_BUILD_TYPE=RelWithDebInfo") != 0)
            return false;
    }
    std::cout << "Building...\n";
    return run("cmake --build " + quote(bin) + " --config RelWithDebInfo --target redorphin redorphin-cli") == 0;
}

fs::path editor(const fs::path &bin)
{
#ifdef _WIN32
    const char *name = "redorphin.exe";
#else
    const char *name = "redorphin";
#endif
    for (fs::path p : {bin / "RelWithDebInfo" / name, bin / name})
        if (fs::exists(p))
            return p;
    return {};
}

void pause()
{
    std::cout << "\nPress Enter to close.";
    std::cin.get();
}

} // namespace

int main(int argc, char **argv)
{
    // The editor inherits this, so if the editor's file is ever this launcher it stops here instead
    // of starting itself again and again.
    if (std::getenv("REDORPHIN_LAUNCHED")) {
        std::cout << "The editor in the build folder is the launcher itself; rebuild with cmake.\n";
        pause();
        return 1;
    }
#ifdef _WIN32
    _putenv("REDORPHIN_LAUNCHED=1");
#else
    setenv("REDORPHIN_LAUNCHED", "1", 1);
#endif
    fs::path src = sourceDir(argv[0]);
    fs::path bin = src / "build";

    bool offline = argc > 1 && std::string(argv[1]) == "--no-update";
    bool pulled = !offline && update(src);

    // Nothing new since the last build: straight in, without waiting on the build tools.
    fs::path exe = editor(bin);
    bool built = true;
    fs::path stamp = bin / "launcher-built.stamp";
    if (pulled || exe.empty() || stale(src, stamp)) {
        built = build(src, bin);
        exe = editor(bin);
        if (built)
            std::ofstream(stamp) << "";
    }
    if (!built) {
        std::cout << "\nThe build failed (see above). If ReDorphin is already open, close it and try again.\n";
        if (exe.empty()) {
            pause();
            return 1;
        }
        std::cout << "Starting the last version that built.\n";
    }
    if (exe.empty()) {
        std::cout << "Could not find the editor in " << bin.string() << ".\n";
        pause();
        return 1;
    }

#ifdef _WIN32
    run("start \"\" /D " + quote(src) + " " + quote(exe));
#else
    run("cd " + quote(src) + " && " + quote(exe) + " &");
#endif
    if (!built)
        pause();
    return 0;
}
