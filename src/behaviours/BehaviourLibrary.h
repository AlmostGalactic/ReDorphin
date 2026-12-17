#pragma once

#include "behaviours/Behaviour.h"

#include <vector>

namespace rd {

const std::vector<BehaviourInfo> &behaviourLibrary();
const BehaviourInfo *findBehaviour(const std::string &name);

} // namespace rd
