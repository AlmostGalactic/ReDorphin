#pragma once

#include "sim/Scene.h"

#include <string>

namespace rd {

bool saveScene(const Scene &scene, const std::string &path, std::string *error = nullptr);
bool loadScene(Scene &scene, const std::string &path, std::string *error = nullptr);

std::string sceneToString(const Scene &scene);
bool sceneFromString(Scene &scene, const std::string &text, std::string *error = nullptr);

} // namespace rd
