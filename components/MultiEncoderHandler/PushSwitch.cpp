#include "PushSwitch.h"

void PushSwitch::reset(const bool down)
{
    m_pressed = down;
    m_reported = true;
    m_hasChanged = false;
}

PushSwitch::Event PushSwitch::update(const bool down, const int64_t nowUs)
{
    if (down != m_pressed && !changedWithin(DEBOUNCE_US, nowUs)) {
        const bool heldLongEnough = nowUs - m_lastChangeUs >= HOLD_US;
        const bool alreadyReported = m_reported;
        m_pressed = down;
        m_reported = !down;
        m_hasChanged = true;
        m_lastChangeUs = nowUs;
        if (down) {
            return Event::Press;
        }
        if (alreadyReported) {
            return Event::None;
        }
        // No update() ran between the hold time and the release: it was still a hold.
        return heldLongEnough ? Event::Hold : Event::ShortRelease;
    }

    if (m_pressed && !m_reported && nowUs - m_lastChangeUs >= HOLD_US) {
        m_reported = true;
        return Event::Hold;
    }
    return Event::None;
}

bool PushSwitch::changedWithin(const int64_t windowUs, const int64_t nowUs) const
{
    return m_hasChanged && nowUs - m_lastChangeUs < windowUs;
}
