#include "include/MultiEncoderHandler.h"
#include "../../include/pin_definitions.h"
#include "QuadratureDecoder.h" // Shared quadrature decoding logic
#include "CwIfShift.h"
#include "esp_log.h"
#include "esp_timer.h"

static const char *TAG = "MultiEncoderHandler";

// LSB, USB, FM and AM: the modes where the EC11E #2 knobs adjust SH (high cut) and SL (low cut).
static constexpr bool hasCutFilters(const int mode)
{
    return mode == 1 || mode == 2 || mode == 4 || mode == 5;
}

// The two halves of the SHIFT/WIDTH knob.
static constexpr bool isFilterKnob(const MultiEncoderHandler::EncoderId encoderId)
{
    using EncoderId = MultiEncoderHandler::EncoderId;
    return encoderId == EncoderId::EC11E2_ENC1 || encoderId == EncoderId::EC11E2_ENC2;
}

// SHIFT tunes the RIT/XIT offset while one of them is on. Not during a scan: RU/RD then
// change the scan speed.
static bool shiftTunesOffset(const radio::RadioState &state)
{
    return (state.vfo.ritOn.load() || state.vfo.xitOn.load()) && state.memory.scanStatus.load() == 0;
}

MultiEncoderHandler::MultiEncoderHandler(radio::RadioManager *radioManager)
    : m_radioManager(radioManager), m_multiKnobEncoder(nullptr), m_pcf8575(nullptr), m_encoderCallback(nullptr),
      m_switchCallback(nullptr)
{}

esp_err_t MultiEncoderHandler::initializeDirectEncoders()
{

    // Multi-knob encoder (GPIO13/14 + switch on GPIO15)
    m_multiKnobEncoder = std::make_unique<SimpleQuadratureEncoder>(PIN_MULTIKNOB_A, PIN_MULTIKNOB_B, PIN_MULTIKNOB_SW);

    // CRITICAL: Set callbacks BEFORE initialize() since the task starts immediately.
    // No acceleration: the multi-knob needs precise 1:1 steps for UI popups, whose
    // step size is configured per control (e.g. step=5 for power).
    m_multiKnobEncoder->setRotationCallback([this](int32_t delta) {
        if (m_encoderCallback) {
            m_encoderCallback(EncoderId::MULTI_KNOB, delta);
        }
    });
    m_multiKnobEncoder->setSwitchCallback([this](bool pressed) {
        if (pressed && m_switchCallback) {
            m_switchCallback(EncoderId::MULTI_KNOB, PushSwitch::Event::Press);
        }
    });

    esp_err_t ret = m_multiKnobEncoder->initialize();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize multi-knob encoder: %s", esp_err_to_name(ret));
        return ret;
    }

    return ESP_OK;
}

esp_err_t MultiEncoderHandler::initializeI2CEncoders(PCF8575Handler *pcf8575Handler)
{
    if (pcf8575Handler == nullptr) {
        ESP_LOGE(TAG, "PCF8575Handler is null");
        return ESP_ERR_INVALID_ARG;
    }

    m_pcf8575 = pcf8575Handler;

    // Configure PCF8575 pins as inputs for EC11E #2 (High Cut / Low Cut control)
    // PCB layout: A1, A2, B1, B2, D1 on P10-P14 (A1/B1=inner, A2/B2=outer)
    esp_err_t ret = m_pcf8575->setPinMode(EC11E2_ENC1_A, true); // P10 (A1): Inner shaft A (High Cut/IF Shift)
    ret |= m_pcf8575->setPinMode(EC11E2_ENC1_B, true);          // P12 (B1): Inner shaft B (High Cut/IF Shift)
    ret |= m_pcf8575->setPinMode(EC11E2_ENC2_A, true);          // P11 (A2): Outer shaft A (Low Cut/Filter Width)
    ret |= m_pcf8575->setPinMode(EC11E2_ENC2_B, true);          // P13 (B2): Outer shaft B (Low Cut/Filter Width)
    ret |= m_pcf8575->setPinMode(EC11E2_SW, true);              // P14 (D1): Inner shaft switch

    // Configure PCF8575 pins as inputs for EC11E #1 (AF/RF Gain)
    // PCB layout: A1, A2, B1, B2, D1 on P0-P4 (A1/B1=inner, A2/B2=outer)
    ret |= m_pcf8575->setPinMode(EC11E1_ENC1_A, true); // P1 (A2): Outer shaft A (RF)
    ret |= m_pcf8575->setPinMode(EC11E1_ENC1_B, true); // P3 (B2): Outer shaft B (RF)
    ret |= m_pcf8575->setPinMode(EC11E1_ENC2_A, true); // P0 (A1): Inner shaft A (AF)
    ret |= m_pcf8575->setPinMode(EC11E1_ENC2_B, true); // P2 (B1): Inner shaft B (AF)
    ret |= m_pcf8575->setPinMode(EC11E1_SW, true);     // P4 (D1): Inner shaft switch (AF mute)

    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure PCF8575 pins");
        return ret;
    }

    // Read initial states
    uint16_t pins = 0;
    ret = m_pcf8575->readAllPins(pins);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read initial PCF8575 state");
        return ret;
    }

    // Initialize EC11E #2 encoder states from current pin states
    const bool enc2_innerA = (pins & (1 << EC11E2_ENC1_A)) != 0;    // Inner shaft A
    const bool enc2_innerB = (pins & (1 << EC11E2_ENC1_B)) != 0;    // Inner shaft B
    const bool enc2_outerA = (pins & (1 << EC11E2_ENC2_A)) != 0;    // Outer shaft A
    const bool enc2_outerB = (pins & (1 << EC11E2_ENC2_B)) != 0;    // Outer shaft B
    const bool enc2_switchPressed = (pins & (1 << EC11E2_SW)) == 0; // Inner shaft switch (active low)

    m_ec11e2Enc1State.lastState = (enc2_innerA ? 0x02 : 0x00) | (enc2_innerB ? 0x01 : 0x00);
    m_ec11e2Enc2State.lastState = (enc2_outerA ? 0x02 : 0x00) | (enc2_outerB ? 0x01 : 0x00);
    m_filterSwitch.reset(enc2_switchPressed);

    // Initialize EC11E #1 encoder states from current pin states
    const bool enc1_outerA = (pins & (1 << EC11E1_ENC1_A)) != 0; // Outer shaft A (RF)
    const bool enc1_outerB = (pins & (1 << EC11E1_ENC1_B)) != 0; // Outer shaft B (RF)
    const bool enc1_innerA = (pins & (1 << EC11E1_ENC2_A)) != 0; // Inner shaft A (AF)
    const bool enc1_innerB = (pins & (1 << EC11E1_ENC2_B)) != 0; // Inner shaft B (AF)
    const bool enc1_sw = (pins & (1 << EC11E1_SW)) == 0;         // Inner shaft switch (active low)

    m_rfGainState.lastState = (enc1_outerA ? 0x02 : 0x00) | (enc1_outerB ? 0x01 : 0x00);
    m_afGainState.lastState = (enc1_innerA ? 0x02 : 0x00) | (enc1_innerB ? 0x01 : 0x00);
    m_afSwitch.reset(enc1_sw);

    m_pcf8575->setCallbacks([this](uint8_t, bool) { handlePCF8575Change(); },
                            [this](const uint16_t pins) { updateSwitches(pins); });

    return ESP_OK;
}

void MultiEncoderHandler::setEncoderCallback(EncoderCallback callback)
{
    m_encoderCallback = callback;
}

void MultiEncoderHandler::setSwitchCallback(SwitchCallback callback)
{
    m_switchCallback = callback;
}

void MultiEncoderHandler::updateSwitches(const uint16_t pins)
{
    const auto update = [this, pins](PushSwitch &knob, const uint8_t pin, const EncoderId encoderId) {
        const bool down = (pins & (1 << pin)) == 0; // active low
        const PushSwitch::Event event = knob.update(down, esp_timer_get_time());
        if (event != PushSwitch::Event::None && m_switchCallback) {
            m_switchCallback(encoderId, event);
        }
    };
    // The inner shafts carry the switches.
    update(m_filterSwitch, EC11E2_SW, EncoderId::EC11E2_ENC1);
    update(m_afSwitch, EC11E1_SW, EncoderId::AF_GAIN);
}

void MultiEncoderHandler::handlePCF8575Change()
{
    // Read all pins to get consistent state
    const uint16_t pins = m_pcf8575->getLastPinStates();

    // Extract EC11E #2 (High Cut/Low Cut control) states
    const bool enc2_innerA = (pins & (1 << EC11E2_ENC1_A)) != 0; // Inner shaft A
    const bool enc2_innerB = (pins & (1 << EC11E2_ENC1_B)) != 0; // Inner shaft B
    const bool enc2_outerA = (pins & (1 << EC11E2_ENC2_A)) != 0; // Outer shaft A
    const bool enc2_outerB = (pins & (1 << EC11E2_ENC2_B)) != 0; // Outer shaft B

    // Extract EC11E #1 (AF/RF Gain) states
    const bool enc1_outerA = (pins & (1 << EC11E1_ENC1_A)) != 0; // Outer shaft A (RF)
    const bool enc1_outerB = (pins & (1 << EC11E1_ENC1_B)) != 0; // Outer shaft B (RF)
    const bool enc1_innerA = (pins & (1 << EC11E1_ENC2_A)) != 0; // Inner shaft A (AF)
    const bool enc1_innerB = (pins & (1 << EC11E1_ENC2_B)) != 0; // Inner shaft B (AF)

    // The switches first, so that a push blocks a twist that arrives with it.
    updateSwitches(pins);
    const int64_t now = esp_timer_get_time();

    // Process EC11E #2 encoders (High Cut/Low Cut control). A push acts at its release, so
    // neither half may turn while it is down.
    const bool filterBlocked =
        m_filterSwitch.isPressed() || m_filterSwitch.changedWithin(SWITCH_ROTATION_DEBOUNCE_US, now);
    processI2CEncoder(m_ec11e2Enc1State, enc2_innerA, enc2_innerB, filterBlocked, EncoderId::EC11E2_ENC1);
    processI2CEncoder(m_ec11e2Enc2State, enc2_outerA, enc2_outerB, filterBlocked, EncoderId::EC11E2_ENC2);

    // Process EC11E #1 encoders (AF/RF Gain)
    const bool afBlocked = m_afSwitch.isPressed() && m_afSwitch.changedWithin(SWITCH_ROTATION_DEBOUNCE_US, now);
    processI2CEncoder(m_rfGainState, enc1_outerA, enc1_outerB, false, EncoderId::RF_GAIN);
    processI2CEncoder(m_afGainState, enc1_innerA, enc1_innerB, afBlocked, EncoderId::AF_GAIN);
}

void MultiEncoderHandler::processI2CEncoder(I2CEncoderState &state, bool pinA, bool pinB, bool blocked,
                                            EncoderId encoderId)
{
    // Build new 2-bit state
    const uint8_t newState = (pinA ? 0x02 : 0x00) | (pinB ? 0x01 : 0x00);

    // Decode quadrature transition
    const int8_t delta = decodeQuadrature(state.lastState, newState);

    if (delta != 0) {
        const int64_t now = esp_timer_get_time();

        if (blocked) {
            // Ignore the twist that comes with a push
            state.accumulator = 0;
        } else {
            // Accumulate transitions (2 transitions = 1 detent for EC11E encoders)
            state.accumulator += delta;

            ESP_LOGD(TAG, "Encoder %d: delta=%d, accumulator=%d (threshold=%d)", static_cast<int>(encoderId), delta,
                     state.accumulator, ACCUMULATOR_THRESHOLD);

            // Only fire callback when accumulator reaches threshold
            if (abs(state.accumulator) >= ACCUMULATOR_THRESHOLD) {
                const int8_t steps = state.accumulator / ACCUMULATOR_THRESHOLD;
                state.accumulator = state.accumulator % ACCUMULATOR_THRESHOLD; // Keep remainder

                ESP_LOGV(TAG, "Encoder %d: FIRED steps=%d, remainder=%d", static_cast<int>(encoderId), steps,
                         state.accumulator);

                // AF/RF gain accelerate with rotation speed. EC11E #2 (filter/IF shift)
                // stays 1:1: it steps discrete filter values that need precise control.
                const bool isGainEncoder = encoderId == EncoderId::RF_GAIN || encoderId == EncoderId::AF_GAIN;
                const int32_t outputSteps =
                    isGainEncoder ? steps * getAccelMultiplier(updateAccelBand(state, now)) : steps;

                if (m_encoderCallback) {
                    m_encoderCallback(encoderId, outputSteps);
                }
            }
        }
    }

    state.lastState = newState;
}

int8_t MultiEncoderHandler::decodeQuadrature(uint8_t oldState, uint8_t newState)
{
    return quadrature::decode(oldState, newState);
}

uint8_t MultiEncoderHandler::updateAccelBand(I2CEncoderState &state, int64_t now)
{
    // Calculate detents per second based on time since last detent
    float detentsPerSec = 0.0f;
    if (state.lastDetentTime > 0) {
        const int64_t timeDelta = now - state.lastDetentTime;
        if (timeDelta > 0) {
            detentsPerSec = 1000000.0f / static_cast<float>(timeDelta); // Convert μs to detents/sec
        }
    }

    // Determine new acceleration band based on speed
    uint8_t newBand = 0;
    if (detentsPerSec >= ACCEL_BAND4_DETENTS_PER_SEC) {
        newBand = 4;
    } else if (detentsPerSec >= ACCEL_BAND3_DETENTS_PER_SEC) {
        newBand = 3;
    } else if (detentsPerSec >= ACCEL_BAND2_DETENTS_PER_SEC) {
        newBand = 2;
    } else if (detentsPerSec >= ACCEL_BAND1_DETENTS_PER_SEC) {
        newBand = 1;
    }

    // Apply hysteresis for downshift to prevent oscillation
    if (newBand < state.accelBand && state.accelBand > 0) {
        // Calculate downshift threshold with hysteresis
        float downThreshold = 0.0f;

        switch (state.accelBand) {
        case 1:
            downThreshold = ACCEL_BAND1_DETENTS_PER_SEC * (1.0f - ACCEL_HYSTERESIS);
            break;
        case 2:
            downThreshold = ACCEL_BAND2_DETENTS_PER_SEC * (1.0f - ACCEL_HYSTERESIS);
            break;
        case 3:
            downThreshold = ACCEL_BAND3_DETENTS_PER_SEC * (1.0f - ACCEL_HYSTERESIS);
            break;
        case 4:
            downThreshold = ACCEL_BAND4_DETENTS_PER_SEC * (1.0f - ACCEL_HYSTERESIS);
            break;
        }

        if (detentsPerSec > downThreshold) {
            newBand = state.accelBand; // Stay in current band (hysteresis)
        }
    }

    state.accelBand = newBand;
    state.lastDetentTime = now;
    return newBand;
}

int32_t MultiEncoderHandler::getAccelMultiplier(uint8_t band)
{
    // AF/RF gain encoders: aggressive acceleration for 0-255 range
    switch (band) {
    case 0:
        return ACCEL_MULT_BAND0;
    case 1:
        return ACCEL_MULT_BAND1;
    case 2:
        return ACCEL_MULT_BAND2;
    case 3:
        return ACCEL_MULT_BAND3;
    case 4:
        return ACCEL_MULT_BAND4;
    default:
        return ACCEL_MULT_BAND0;
    }
}

bool MultiEncoderHandler::ensureGainPrimed(const char *cacheKey, const char *readCommand,
                                           std::atomic<uint64_t> &lastQueryTime)
{
    // Re-query at most this often while waiting for the radio to answer.
    constexpr uint64_t PRIME_QUERY_THROTTLE_US = 500000;

    const auto &state = m_radioManager->getState();
    if (state.commandCache.get(cacheKey) != 0) {
        return true;
    }

    const uint64_t now = esp_timer_get_time();
    const uint64_t lastQuery = lastQueryTime.load();
    if (lastQuery == 0 || (now - lastQuery) >= PRIME_QUERY_THROTTLE_US) {
        lastQueryTime.store(now);
        m_radioManager->dispatchMessage(m_radioManager->getPanelCATHandler(), readCommand);
        ESP_LOGI(TAG, "%s not cached - querying radio (%s), ignoring this detent", cacheKey, readCommand);
    }
    return false;
}

// True when the other half of the SHIFT/WIDTH knob turned a moment ago. Otherwise remembers this click.
bool MultiEncoderHandler::draggedAlong(const EncoderId encoderId)
{
    const int64_t now = esp_timer_get_time();
    if (encoderId != m_menuHalf && now - m_menuClickUs < OTHER_HALF_GUARD_US) {
        ESP_LOGD(TAG, "Encoder %d detent ignored: the other half just turned", static_cast<int>(encoderId));
        return true;
    }
    m_menuHalf = encoderId;
    m_menuClickUs = now;
    return false;
}

void MultiEncoderHandler::turnAtDisplay(const EncoderId encoderId, const int32_t delta)
{
    using KnobEvent = radio::DisplaySink::KnobEvent;
    if (draggedAlong(encoderId)) {
        return;
    }
    m_radioManager->sendDisplayKnob(encoderId == EncoderId::EC11E2_ENC1 ? KnobEvent::Shift : KnobEvent::Width, delta);
}

// Whether a click of this half of the SHIFT/WIDTH knob goes to the display. The level that belongs
// to an open strip is a value popup here, so SHIFT turns it as always.
bool MultiEncoderHandler::worksAtDisplay(const EncoderId encoderId) const
{
    using KnobUse = radio::DisplaySink::KnobUse;
    const KnobUse use = m_radioManager->displayKnobUse();
    const bool turnsLevel =
        use == KnobUse::Strip && encoderId == EncoderId::EC11E2_ENC1 && m_radioManager->isMultiOpen();
    return use != KnobUse::None && !turnsLevel;
}

// The caller holds the dispatch lock, as in the callbacks below.
void MultiEncoderHandler::turnMultiMenu(const EncoderId encoderId, const int32_t delta)
{
    if (draggedAlong(encoderId)) {
        return;
    }

    if (encoderId == EncoderId::EC11E2_ENC1) {
        m_radioManager->adjustUIValueFine(static_cast<int>(delta));
    } else {
        m_radioManager->selectMultiItem(static_cast<int>(delta));
    }
    m_radioManager->recordEncoderActivity();
}

void MultiEncoderHandler::pushFilterKnob(const PushSwitch::Event event)
{
    if (m_radioManager->getOnOffState() != 1) {
        return;
    }
    if (m_radioManager->isMultiOpen()) {
        m_radioManager->exitUIMode(true);
        return;
    }
    if (event == PushSwitch::Event::ShortRelease) {
        m_radioManager->openMulti();
        return;
    }

    // Hold
    const int currentMode = m_radioManager->getState().vfo.mode.load();
    if (radio::cat::cw_if_shift::appliesInMode(currentMode)) {
        // Reset IF Shift: centre the passband on the CW pitch
        m_radioManager->resetIfShift();
        ESP_LOGI(TAG, "SHIFT/WIDTH held: IF Shift reset to the CW pitch");
    } else if (currentMode == 4) { // FM
        m_radioManager->toggleFmNarrow();
        ESP_LOGI(TAG, "SHIFT/WIDTH held: FM normal/narrow toggled");
    } else if (hasCutFilters(currentMode)) { // SSB and AM
        m_radioManager->resetCuts();
        ESP_LOGI(TAG, "SHIFT/WIDTH held: filter reset to the radio's default");
    }
}

void MultiEncoderHandler::configureDefaultCallbacks()
{
    // Guard window for AF gain switch press (ignore rotation within 150ms)
    static constexpr uint64_t AF_SWITCH_GUARD_US = 150000;

    setEncoderCallback([this](EncoderId encoderId, int32_t delta) {
        ESP_LOGV(TAG, "Encoder %d rotated: delta=%ld", static_cast<int>(encoderId), delta);

        // The settings of the display work without the radio. The display wakes itself, so
        // that the click that wakes it changes nothing.
        if (isFilterKnob(encoderId) && worksAtDisplay(encoderId)) {
            if (!m_radioManager->getState().panelLock.load(std::memory_order_relaxed)) {
                turnAtDisplay(encoderId, delta);
            }
            return;
        }

        // Check if radio interface is on before processing encoder changes
        if (m_radioManager->getOnOffState() != 1) {
            ESP_LOGV(TAG, "Radio interface OFF, ignoring encoder input");
            return;
        }

        // Check panel lock state - block all multi-encoder input when locked
        if (m_radioManager->getState().panelLock.load(std::memory_order_relaxed)) {
            ESP_LOGV(TAG, "Panel is LOCKED, ignoring encoder %d input", static_cast<int>(encoderId));
            return;
        }

        // Signal user activity to wake display (debounced UIPS1)
        m_radioManager->signalUserActivity();

        // R6: one detent is one critical section. The cached values read below (gain,
        // IF shift, mode, the UI popup) and the frames dispatched from them cannot be
        // split by a CAT set or by a button/display change to the popup.
        // A lock timeout (logged) means dispatch is stuck: drop the detent rather than
        // adjust from unlocked reads and wait on every dispatch.
        const auto dispatchScope = m_radioManager->lockDispatch();
        if (!dispatchScope.owns_lock()) {
            ESP_LOGW(TAG, "Encoder %d detent dropped - dispatch lock unavailable", static_cast<int>(encoderId));
            return;
        }

        if (isFilterKnob(encoderId) && m_radioManager->isMultiOpen()) {
            turnMultiMenu(encoderId, delta);
            return;
        }

        auto &state = m_radioManager->getState();

        switch (encoderId) {
        case EncoderId::RF_GAIN: {
            // RF Gain encoder: 0-255 range, accumulate delta.
            // Drop the detent if the radio's value was never read (would jump to ~0).
            if (!ensureGainPrimed("RG", "RG;", m_rfGainPrimeQueryTime)) {
                return;
            }
            int rfGainValue = state.rx.rfGain.load();
            rfGainValue += static_cast<int>(delta);
            if (rfGainValue < 0) rfGainValue = 0;
            if (rfGainValue > 255) rfGainValue = 255;

            // Set flag to prevent race condition with polling
            state.panelActivity.rfGainKnob.adjusting.store(true);
            state.panelActivity.rfGainKnob.lastAdjustUs.store(esp_timer_get_time());
            m_radioManager->setRfGain(rfGainValue);
            break;
        }

        case EncoderId::AF_GAIN: {
            // AF Gain encoder: 0-255 range, accumulate delta
            // Ignore rotation events within 150ms of switch press
            const uint64_t now = esp_timer_get_time();
            if ((now - m_afGainSwitchPressTime.load()) < AF_SWITCH_GUARD_US) {
                ESP_LOGV(TAG, "AF_GAIN rotation ignored (within 150ms of switch press)");
                return;
            }

            // Drop the detent if the radio's value was never read (would jump to ~0).
            if (!ensureGainPrimed("AG", "AG0;", m_afGainPrimeQueryTime)) {
                return;
            }

            int afGainValue = state.rx.afGain.load();
            afGainValue += static_cast<int>(delta);
            if (afGainValue < 0) afGainValue = 0;
            if (afGainValue > 255) afGainValue = 255;

            // Set flag to prevent race condition with polling
            state.panelActivity.afGainKnob.adjusting.store(true);
            state.panelActivity.afGainKnob.lastAdjustUs.store(esp_timer_get_time());
            m_radioManager->setAfGain(afGainValue);
            // An accepted adjustment ends the panel mute, and the OpenRRC override
            // with it (no-op unless CONFIG_RADIOCORE_OPENRRC).
            const bool panelWasMuted = m_afMuted;
            m_afMuted = false;
            m_radioManager->releaseOpenRrcMuteAfterAdjust(panelWasMuted);
            break;
        }

        case EncoderId::MULTI_KNOB: {
            if (m_radioManager->isUIModeActive()) {
                m_radioManager->adjustUIValue(static_cast<int>(delta));
                m_radioManager->recordEncoderActivity();
                break;
            }
            // Send CH (MULTI/CH encoder) CAT commands to radio
            // CH0; = Up one step (CW rotation), CH1; = Down one step (CCW rotation)
            const int32_t absDelta = std::abs(delta);
            const char *command = (delta > 0) ? "CH0;" : "CH1;";

            // Send one CH command per encoder step
            for (int32_t i = 0; i < absDelta; i++) {
                m_radioManager->dispatchMessage(m_radioManager->getPanelCATHandler(), command);
            }
            break;
        }

        case EncoderId::EC11E2_ENC1: {
            // EC11E #2 Encoder 1 (Inner shaft): RIT/XIT offset while one of them is on, else
            // High Cut (LSB/USB/FM/AM) or IF Shift (CW/CW-R)
            if (shiftTunesOffset(state)) {
                m_radioManager->adjustRitXit(static_cast<int>(delta));
                m_radioManager->recordEncoderActivity();
                break;
            }
            const int currentMode = state.vfo.mode.load();
            if (radio::cat::cw_if_shift::appliesInMode(currentMode)) {
                // IF Shift: one 50 Hz radio step per click, from the shift the radio
                // applies (an unread 0 counts as 300); setIfShift clamps to 300-1000.
                const int currentShift = radio::cat::cw_if_shift::effectiveHz(state.rx.ifShiftValue.load());
                const int newShift = currentShift + static_cast<int>(delta) * radio::cat::cw_if_shift::kStepHz;

                m_radioManager->setIfShift(newShift);
                ESP_LOGI(TAG, "EC11E2_ENC1: IF Shift %d -> %d Hz", currentShift, newShift);
            } else if (hasCutFilters(currentMode)) {
                // High Cut: adjust by delta
                m_radioManager->setHighCut(static_cast<int>(delta));
                ESP_LOGV(TAG, "EC11E2_ENC1: HIGH CUT adjusted (delta=%ld)", delta);
            } else {
                ESP_LOGV(TAG, "EC11E2_ENC1: No function in current mode (%d)", currentMode);
            }
            break;
        }

        case EncoderId::EC11E2_ENC2: {
            // EC11E #2 Encoder 2 (Outer shaft): Low Cut (LSB/USB/FM/AM) or Filter Width (CW/FSK)
            const int currentMode = state.vfo.mode.load();

            if (hasCutFilters(currentMode)) {
                // Low Cut: adjust by delta
                m_radioManager->setLowCut(static_cast<int>(delta));
                ESP_LOGV(TAG, "EC11E2_ENC2: LOW CUT adjusted (delta=%ld)", delta);
            } else {
                // Other modes: use setFilterWidth for CW/FSK bandwidth control
                m_radioManager->setFilterWidth(static_cast<int>(delta));
                ESP_LOGV(TAG, "EC11E2_ENC2: Filter width adjusted (delta=%ld)", delta);
            }
            break;
        }

        default:
            ESP_LOGW(TAG, "Unknown encoder ID: %d", static_cast<int>(encoderId));
            break;
        }
    });

    setSwitchCallback([this](EncoderId encoderId, PushSwitch::Event event) {
        // SHIFT/WIDTH acts on the length of the push, the other knobs on the press.
        const bool actsOnPress = encoderId != EncoderId::EC11E2_ENC1;
        if (actsOnPress != (event == PushSwitch::Event::Press)) {
            return;
        }

        // Check panel lock state - block all multi-encoder switches when locked
        if (m_radioManager->getState().panelLock.load(std::memory_order_relaxed)) {
            ESP_LOGV(TAG, "Panel is LOCKED, ignoring encoder %d switch", static_cast<int>(encoderId));
            return;
        }

        if (isFilterKnob(encoderId) && m_radioManager->displayKnobUse() != radio::DisplaySink::KnobUse::None) {
            using KnobEvent = radio::DisplaySink::KnobEvent;
            m_radioManager->sendDisplayKnob(event == PushSwitch::Event::Hold ? KnobEvent::Hold : KnobEvent::Push);
            return;
        }

        // Signal user activity to wake display (debounced UIPS1)
        m_radioManager->signalUserActivity();

        // R6: the switch action and the state it reads are one critical section. On a
        // lock timeout (logged) the press is dropped, so e.g. the AF mute latch cannot
        // flip without its AG frame reaching the radio.
        const auto dispatchScope = m_radioManager->lockDispatch();
        if (!dispatchScope.owns_lock()) {
            ESP_LOGW(TAG, "Encoder %d switch dropped - dispatch lock unavailable", static_cast<int>(encoderId));
            return;
        }

        auto &state = m_radioManager->getState();

        switch (encoderId) {
        case EncoderId::AF_GAIN: {
            // AF Gain switch: mute/unmute audio (PCB has switch on inner/AF shaft)
            // Record timestamp of switch press to guard against accidental rotation
            m_afGainSwitchPressTime.store(esp_timer_get_time());

            m_afMuted = !m_afMuted; // Toggle mute state

            if (m_afMuted) {
                // Mute: save current gain and set to 0
                m_savedAfGainValue = state.rx.afGain.load();
                m_radioManager->setAfGain(0);
                ESP_LOGI(TAG, "AF MUTED (saved gain: %d)", m_savedAfGainValue);
            } else {
                // Unmute: restore saved gain
                m_radioManager->setAfGain(m_savedAfGainValue);
                ESP_LOGI(TAG, "AF UNMUTED (restored gain: %d)", m_savedAfGainValue);
            }
            // Also request OpenRRC's RTP mute (no-op unless CONFIG_RADIOCORE_OPENRRC).
            // The target is the absolute AF latch state, never the last OpenRRC readback:
            // the latch and the RTP state are independent and are not forced equal.
            m_radioManager->requestOpenRrcMute(m_afMuted);
            break;
        }

        case EncoderId::RF_GAIN:
            ESP_LOGI(TAG, "RF_GAIN switch pressed");
            // RF Gain encoder has no switch on this PCB
            break;

        case EncoderId::MULTI_KNOB: {
            if (m_radioManager->isUIModeActive()) {
                m_radioManager->exitUIMode(true); // Confirm and close the popup
                break;
            }
            // Multi-knob switch: Toggle VFO A/B (FR command)
            const int currentVfo = state.vfo.currentRxVfo.load();
            const char *command = (currentVfo == 0) ? "FR1;" : "FR0;";
            m_radioManager->dispatchMessage(m_radioManager->getPanelCATHandler(), command);
            ESP_LOGI(TAG, "MULTI_KNOB: VFO toggle %s -> %s", currentVfo == 0 ? "A" : "B", currentVfo == 0 ? "B" : "A");
            break;
        }

        case EncoderId::EC11E2_ENC1:
            pushFilterKnob(event);
            break;

        case EncoderId::EC11E2_ENC2:
            // EC11E #2 Encoder 2: No switch (outer shaft)
            ESP_LOGW(TAG, "EC11E2_ENC2 switch event (unexpected - outer shaft has no switch on this PCB)");
            break;

        default:
            break;
        }
    });
}
