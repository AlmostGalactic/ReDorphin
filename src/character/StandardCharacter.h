#pragma once

#include "character/CharacterDef.h"

namespace rd {

// Average adult male, 1.80 m and about 80 kg. Segment masses follow de Leva (1996); the
// joint ranges are typical active ranges of motion for an adult.
const CharacterDef &standardCharacter();
// How big a body is next to the standard one, for distances that should grow with it.
float bodyScale(const CharacterDef &def);

} // namespace rd
