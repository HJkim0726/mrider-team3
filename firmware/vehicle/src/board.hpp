#pragma once

#include "control.hpp"

namespace mitt {

void startBoard();
BoardSample readBoard(uint32_t nowUs);
void applyOutputs(const Actuation &out);
void feedWatchdog();

} // namespace mitt
