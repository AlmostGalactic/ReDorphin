#include "App.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

namespace {

void usage()
{
    std::printf("usage: redorphin [scene.rdscene] [options]\n"
                "  --size WxH                 window or image size\n"
                "  --camera YAW,PITCH,DIST    camera angles in degrees and distance in metres\n"
                "  --render DIR               render frames to PNG files and quit\n"
                "  --frames FIRST:LAST[:STEP] frame range for --render\n"
                "  --no-follow                keep the camera still while rendering\n"
                "  --screenshot FILE          save a PNG of the whole window and quit\n"
                "  --at FRAME                 playhead frame for --screenshot\n"
                "  --live                     take the screenshot in live mode\n");
}

} // namespace

int main(int argc, char **argv)
{
    rd::AppOptions o;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto next = [&]() -> const char * { return i + 1 < argc ? argv[++i] : ""; };
        if (a == "--help" || a == "-h") {
            usage();
            return 0;
        } else if (a == "--size") {
            std::sscanf(next(), "%dx%d", &o.width, &o.height);
        } else if (a == "--camera") {
            float y = 0, p = 0, d = 0;
            if (std::sscanf(next(), "%f,%f,%f", &y, &p, &d) == 3) {
                o.cameraYaw = y * 3.14159265f / 180.0f;
                o.cameraPitch = p * 3.14159265f / 180.0f;
                o.cameraDistance = d;
            }
        } else if (a == "--render") {
            o.renderDir = next();
        } else if (a == "--frames") {
            std::sscanf(next(), "%d:%d:%d", &o.renderFirst, &o.renderLast, &o.renderStep);
        } else if (a == "--no-follow") {
            o.follow = false;
        } else if (a == "--screenshot") {
            o.screenshot = next();
        } else if (a == "--at") {
            o.screenshotFrame = std::atoi(next());
        } else if (a == "--live") {
            o.screenshotLive = true;
        } else if (!a.empty() && a[0] != '-') {
            o.scene = a;
        } else {
            usage();
            return 1;
        }
    }
    rd::App app(std::move(o));
    return app.run();
}
