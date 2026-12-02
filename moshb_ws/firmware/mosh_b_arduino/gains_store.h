// Gains in EEPROM, so tuned values survive power cycles ($W saves, boot loads).
#ifndef GAINS_STORE_H
#define GAINS_STORE_H

#include "wheel.h"

bool loadGains(Gains &left, Gains &right);        // false (and nothing changed) if the EEPROM holds no valid record
void saveGains(const Gains &left, const Gains &right);

#endif
