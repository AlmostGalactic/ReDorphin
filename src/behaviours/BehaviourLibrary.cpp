#include "behaviours/BehaviourLibrary.h"

#include "behaviours/Registry.h"

#include <algorithm>

namespace rd {

const std::vector<BehaviourInfo> &behaviourLibrary()
{
    static const std::vector<BehaviourInfo> lib = [] {
        std::vector<BehaviourInfo> v;
        reg::armPoses(v);
        reg::oscillators(v);
        reg::stiffness(v);
        reg::balance(v);
        reg::falling(v);
        reg::effects(v);
        std::stable_sort(v.begin(), v.end(), [](const BehaviourInfo &a, const BehaviourInfo &b) {
            if (a.category != b.category)
                return int(a.category) < int(b.category);
            return a.name < b.name;
        });
        return v;
    }();
    return lib;
}

const BehaviourInfo *findBehaviour(const std::string &name)
{
    for (const BehaviourInfo &b : behaviourLibrary())
        if (b.name == name)
            return &b;
    return nullptr;
}

} // namespace rd
