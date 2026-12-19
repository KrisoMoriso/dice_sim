#pragma once

#include <dice/batch.hpp>
#include <string>

namespace dice {

struct Camera {
    double yaw = 0.26;
    double elevation = 0.92;
    double zoom = 1.0;
};

struct Inspector {
    Experiment config;
    std::uint32_t seed = 0;
    int tick = 0, expected = 0, actual = 0;
    bool batch = false;
    // A batch stores only the peak location. Rebuild that throw incrementally.
    Recording recording;
    Trial scratch;
    bool loading() const { return batch && scratch.tick < tick; }
    SolverTrace trace;
    int call = 0, contact = 0, pass = 0;
    bool checks = false;
    const SolverCall& solve() const { return trace.calls[call]; }
    const SolverPass& currentPass() const { return solve().passes[pass]; }
    void inspect(const Recording& source);
    void selectCall(int index);
};

struct Display {
    int width = 0;
    int height = 0;
    int nextHz = 10000;
    int hz = nextHz; // fixed for the lifetime of a recording
    bool paused = false;
    bool slow = false;
    bool ready = true;
    int count = 3;
    double launchSpeed = 1.0;
    std::uint32_t seed = 0;
    bool paths = false;
    bool follow = false;
    bool telemetry = false;
    bool graphs = false;
    int selected = 0;
    double fps = 0;
    double updatesPerSecond = 0;
    double microsPerStep = 0;
    bool showStats = false;
    std::optional<Inspector> inspector;
    bool panelOpen() const { return showStats || inspector.has_value(); }
    unsigned throws = 1000;
    Statistics stats;
    FailedThrows failures;
    bool fromCsv = false;
    bool showTimeouts = false;
    unsigned failureIndex = 0;
    bool replayingFailure = false;
    const std::vector<FailedThrow>& cases() const {
        return showTimeouts ? failures.timeouts : failures.tilted;
    }
    std::string statsMessage;
    int hoverSum = 0;

    void adjustRate(bool increase);
};

enum class StatsAction {
    none, toggle, run, cancel, save, tilted, timeouts, previous, next, replay,
    batchMax, recordingMax, currentTick, back, prevCall, nextCall, prevContact, nextContact,
    firstPass, lastPass, worstContact, toggleChecks
};
StatsAction statsClick(Display& display, double x, double y);
int sumAt(const Display& display, double x, double y);

// Hit-test in normalized window coordinates, with the origin at top left.
bool clickOverlay(Display& display, double x, double y);
bool contactButtonHit(const Display& display, double x, double y);
bool adjustLaunchSpeed(Display& display, double x, double y, bool captured);
// Returns no value outside the scrubber unless the pointer is captured.
std::optional<int> scrubTick(const Display& display, int end, double x, double y, bool captured);

void render(const Cube& cube, const Tray& tray, std::span<const Pose> poses,
            const Camera& camera, const Display& display, const Trial& trial, const Recording& recording);

} // namespace dice
