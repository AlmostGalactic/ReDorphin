#pragma once

#include <map>
#include <string>
#include <vector>

namespace rd {

enum class ParamType { Float, Int, Bool, Choice, Objects };

struct ParamDef {
    std::string name;
    ParamType type = ParamType::Float;
    float min = 0.0f;
    float max = 1.0f;
    float def = 0.0f;
    std::vector<std::string> choices; // for Choice; value is the index
    std::string help;
    bool randomDefault = false;       // "Random" seeds
};

// Something in the scene an event or behaviour can point at: a whole character or prop, or one
// mass object of a character.
struct ObjectRef {
    enum class Kind { Character, Prop } kind = Kind::Character;
    int index = -1;
    int part = -1; // -1 = whole object

    bool valid() const { return index >= 0; }
    bool operator==(const ObjectRef &o) const { return kind == o.kind && index == o.index && part == o.part; }
};

using ObjectList = std::vector<ObjectRef>;

struct ParamValues {
    std::map<std::string, float> numbers;
    std::map<std::string, ObjectList> objects;

    float get(const std::string &name, float fallback = 0.0f) const
    {
        auto it = numbers.find(name);
        return it == numbers.end() ? fallback : it->second;
    }
    bool flag(const std::string &name) const { return get(name) > 0.5f; }
    int integer(const std::string &name) const { return int(get(name) + 0.5f); }
    const ObjectList &list(const std::string &name) const
    {
        static const ObjectList empty;
        auto it = objects.find(name);
        return it == objects.end() ? empty : it->second;
    }
};

inline ParamDef pFloat(std::string name, float min, float max, float def, std::string help = {})
{
    ParamDef p;
    p.name = std::move(name);
    p.min = min;
    p.max = max;
    p.def = def;
    p.help = std::move(help);
    return p;
}

inline ParamDef pBool(std::string name, bool def, std::string help = {})
{
    ParamDef p = pFloat(std::move(name), 0, 1, def ? 1.0f : 0.0f, std::move(help));
    p.type = ParamType::Bool;
    return p;
}

inline ParamDef pInt(std::string name, int min, int max, int def, std::string help = {})
{
    ParamDef p = pFloat(std::move(name), float(min), float(max), float(def), std::move(help));
    p.type = ParamType::Int;
    return p;
}

inline ParamDef pChoice(std::string name, std::vector<std::string> choices, int def, std::string help = {})
{
    ParamDef p = pFloat(std::move(name), 0, float(choices.size() - 1), float(def), std::move(help));
    p.type = ParamType::Choice;
    p.choices = std::move(choices);
    return p;
}

inline ParamDef pObjects(std::string name, std::string help = {})
{
    ParamDef p;
    p.name = std::move(name);
    p.type = ParamType::Objects;
    p.help = std::move(help);
    return p;
}

inline ParamDef pSeed()
{
    ParamDef p = pInt("Random number seed", 1, 10000, 1, "Sequence of random numbers used for noise.");
    p.randomDefault = true;
    return p;
}

ParamValues defaultValues(const std::vector<ParamDef> &defs, unsigned seed);

} // namespace rd
