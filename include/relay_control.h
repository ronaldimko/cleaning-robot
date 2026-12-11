#pragma once

#include <Arduino.h>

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

    // Set output latch to inactive before changing GPIO mode to OUTPUT.
    // Hardware pull resistors are still required to guarantee reset-time state.
    void begin();

    // target commands determine requested direction; current commands describe
    // the ramped drive commands. Track relays switch only after current command
    // has reached zero and the direction deadtime has elapsed.
    RelayOutputState update(float leftTarget, float rightTarget,
                            float leftCurrent, float rightCurrent,
                            bool brushReverseRequest,
                            bool inputsValid, bool controlPermitted,
                            uint32_t nowMs);

    RelayOutputState getState() const;
    void forceInactive();

private:
    struct TrackDirection {
        bool reverse = false;
        bool switching = false;
        bool pendingReverse = false;
        uint32_t switchStartedMs = 0;
    };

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
    TrackDirection leftTrack_;
    TrackDirection rightTrack_;
    RelayOutputState state_;

    bool updateTrack(TrackDirection& track, float target,
                     float current, uint32_t nowMs);
    void writeRelay(uint8_t pin, bool reverse, bool activeLow);
    void publishState(bool leftReady, bool rightReady,
                      float leftCommand, float rightCommand,
                      bool enabled);
};
