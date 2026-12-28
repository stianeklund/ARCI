#pragma once

#include "RadioState.h"
#include "UIState.h"

namespace radio::multi_menu {

/**
 * The items of the MULTI menu on the SHIFT/WIDTH knob: one half picks an item, the other
 * changes its value (PanelUiController). Only items that act in the current mode, on a
 * function that is on, are offered.
 */

bool isItem(UIControl control);
bool isAvailable(UIControl item, const RadioState &state);

// The item delta clicks away from `from`, skipping what is not available. Stops at both ends.
UIControl step(UIControl from, int delta, const RadioState &state);

// The item the menu opens on: the last one shown, or output power when that one does not apply now.
UIControl openingItem(UIControl last, const RadioState &state);

} // namespace radio::multi_menu
