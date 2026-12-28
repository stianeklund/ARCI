#pragma once

#include <cstdint>
#include "MultiEncoderHandler.h"

// Feeds knob events to the real callbacks (configureDefaultCallbacks), without hardware.
class MultiEncoderHandlerTestAccess {
public:
    using EncoderId = MultiEncoderHandler::EncoderId;
    using Event = PushSwitch::Event;

    static void sendSwitch(MultiEncoderHandler &handler, const EncoderId id, const Event event)
    {
        handler.m_switchCallback(id, event);
    }
    static void press(MultiEncoderHandler &handler, const EncoderId id) { sendSwitch(handler, id, Event::Press); }
    static void rotate(MultiEncoderHandler &handler, const EncoderId id, const int32_t delta)
    {
        handler.m_encoderCallback(id, delta);
    }

    // A push of the SHIFT/WIDTH knob.
    static void tapFilterKnob(MultiEncoderHandler &handler)
    {
        press(handler, EncoderId::EC11E2_ENC1);
        sendSwitch(handler, EncoderId::EC11E2_ENC1, Event::ShortRelease);
    }
    static void holdFilterKnob(MultiEncoderHandler &handler)
    {
        press(handler, EncoderId::EC11E2_ENC1);
        sendSwitch(handler, EncoderId::EC11E2_ENC1, Event::Hold);
    }
    // As if the last click in the MULTI menu was long ago.
    static void forgetLastMultiClick(MultiEncoderHandler &handler)
    {
        handler.m_multiClickUs = -MultiEncoderHandler::OTHER_HALF_GUARD_US;
    }

    static void pressAf(MultiEncoderHandler &handler) { press(handler, EncoderId::AF_GAIN); }
    static void rotateAf(MultiEncoderHandler &handler, const int32_t delta)
    {
        // An accepted detent without waiting out the physical switch guard.
        handler.m_afGainSwitchPressTime.store(0);
        rotate(handler, EncoderId::AF_GAIN, delta);
    }
};
