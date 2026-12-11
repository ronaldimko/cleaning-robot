#pragma once

#include <stdint.h>
#include "relay_logic.h"

struct RelayOutputState {
    bool leftReverse;
    bool rightReverse;
    bool brushReverse;
    bool leftDirectionReady;
    bool rightDirectionReady;
    float leftDriveCommand;
    float rightDriveCommand;
    bool enabled;

    RelayOutputState()
        : leftReverse(false), rightReverse(false), brushReverse(false),
          leftDirectionReady(false), rightDirectionReady(false),
          leftDriveCommand(0.0f), rightDriveCommand(0.0f), enabled(false) {}
};

class RelayController {
public:
    RelayController(uint8_t leftPin, uint8_t rightPin, uint8_t brushPin,
                    bool leftActiveLow, bool rightActiveLow, bool brushActiveLow,
                    bool outputsEnabled, uint32_t trackDirectionDwellMs = 300,
                    float zeroThreshold = 0.01f);

    void begin();
    RelayOutputState update(float leftTarget, float rightTarget,
                            float leftCurrent, float rightCurrent,
                            bool brushReverseRequest,
                            bool inputsValid, bool controlPermitted,
                            uint32_t nowMs);
    RelayOutputState getState() const;
    void forceInactive();

private:
    uint8_t leftPin_;
    uint8_t rightPin_;
    uint8_t brushPin_;
    bool leftActiveLow_;
    bool rightActiveLow_;
    bool brushActiveLow_;
    bool outputsEnabled_;
    uint32_t directionDwellMs_;
    float zeroThreshold_;
    bool begun_ = false;
    bool brushReverse_ = false;
    TrackRelayLogic leftTrack_;
    TrackRelayLogic rightTrack_;
    RelayOutputState state_;

    void writeRelay(uint8_t pin, bool reverse, bool activeLow);
    void publishState(bool leftReady, bool rightReady,
                      float leftCommand, float rightCommand,
                      bool enabled);
};
