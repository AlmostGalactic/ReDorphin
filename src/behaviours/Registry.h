#pragma once

#include "behaviours/Behaviour.h"

#include <vector>

namespace rd::reg {

void stiffness(std::vector<BehaviourInfo> &out);
void armPoses(std::vector<BehaviourInfo> &out);
void oscillators(std::vector<BehaviourInfo> &out);
void balance(std::vector<BehaviourInfo> &out);
void falling(std::vector<BehaviourInfo> &out);
void effects(std::vector<BehaviourInfo> &out);

template <typename T>
std::function<std::unique_ptr<Behaviour>()> make()
{
    return [] { return std::make_unique<T>(); };
}

} // namespace rd::reg
