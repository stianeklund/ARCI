#include "MultiMenu.h"
#include <algorithm>
#include <array>
#include <cstdlib>

namespace radio::multi_menu {
namespace {
constexpr int MODE_CW = 3;
constexpr int MODE_FSK = 6;
constexpr int MODE_CW_R = 7;
constexpr int MODE_FSK_R = 9;

// In knob order. Output power is always available, so a step always ends on an item.
constexpr std::array ITEMS{
    UIControl::Power,          UIControl::CarrierLevel,    UIControl::KeyingSpeed, UIControl::CwCarrierLevel,
    UIControl::NrLevel,        UIControl::Nr2Speed,        UIControl::NbLevel,     UIControl::NotchFrequency,
    UIControl::ProcInputLevel, UIControl::ProcOutputLevel,
};
static_assert(ITEMS.front() == UIControl::Power);
} // namespace

bool isItem(const UIControl control)
{
    return std::find(ITEMS.begin(), ITEMS.end(), control) != ITEMS.end();
}

bool isAvailable(const UIControl item, const RadioState &state)
{
    const int mode = state.vfo.mode.load();
    const bool cw = mode == MODE_CW || mode == MODE_CW_R;
    const bool fsk = mode == MODE_FSK || mode == MODE_FSK_R;

    switch (item) {
    case UIControl::Power:
        return true;
    case UIControl::CarrierLevel: // TX monitor
        return !cw;
    case UIControl::KeyingSpeed:
    case UIControl::CwCarrierLevel:
        return cw;
    case UIControl::NrLevel:
        return state.rx.noiseReductionMode.load() == 1;
    case UIControl::Nr2Speed:
        return state.rx.noiseReductionMode.load() == 2;
    case UIControl::NbLevel:
        return state.rx.noiseBlanker.load() != 0;
    case UIControl::NotchFrequency:
        return state.rx.notchFilterMode.load() == 2; // Manual Notch
    case UIControl::ProcInputLevel:
    case UIControl::ProcOutputLevel:
        return state.tx.processor.load() != 0 && !cw && !fsk;
    default:
        return false;
    }
}

UIControl step(const UIControl from, const int delta, const RadioState &state)
{
    const auto found = std::find(ITEMS.begin(), ITEMS.end(), from);
    if (found == ITEMS.end()) {
        return ITEMS.front();
    }

    const int direction = delta < 0 ? -1 : 1;
    const int last = static_cast<int>(ITEMS.size()) - 1;
    int index = static_cast<int>(found - ITEMS.begin());
    int clicksLeft = std::abs(delta);
    for (int next = index + direction; clicksLeft > 0 && next >= 0 && next <= last; next += direction) {
        if (isAvailable(ITEMS[next], state)) {
            index = next;
            --clicksLeft;
        }
    }
    return openingItem(ITEMS[index], state);
}

UIControl openingItem(const UIControl last, const RadioState &state)
{
    return isAvailable(last, state) ? last : ITEMS.front();
}

} // namespace radio::multi_menu
