#ifndef LOCATION_DICTIONARY_HPP
#define LOCATION_DICTIONARY_HPP

#include <vector2.hpp>

const vector2<float> RED_HEAL_POS = vector2<float>(-5.615, -2.357);
const vector2<float> BLUE_HEAL_POS = vector2<float>(5.615, -2.357);
vector2<float> HEAL_POS(bool red) { return red ? RED_HEAL_POS : BLUE_HEAL_POS; }

#endif
