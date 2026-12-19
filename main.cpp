#include <dice/renderer.hpp>
#include <dice/options.hpp>
#include <dice/csv.hpp>
#include <dice/save_dialog.hpp>
#include <GLFW/glfw3.h>

#include <algorithm>
#include <charconv>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <memory>
#include <random>
#include <string_view>

namespace dice {
void Inspector::selectCall(int index) {
    call = index;
    pass = int(solve().passes.size()) - 1;
    contact = currentPass().worst();
}

void Inspector::inspect(const Recording& source) {
    trace = source.inspect(tick);
    if (!trace.calls.empty()) {
        const auto longest = std::ranges::max_element(trace.calls, {}, [](const SolverCall& c) {
            return c.passes.size();
        });
        actual = int(longest->passes.size());
        selectCall(int(longest - trace.calls.begin()));
        checks = !solve().converged;
    }
}
} // namespace dice

namespace {
using namespace dice;
using Clock = std::chrono::steady_clock;

struct App {
    Cube cube;
    Tray tray;
    double patchModulus = tray.cornerModulus;
    Trial trial;
    Recording recording;
    std::array<Pose, maxDice> previous;
    Camera camera;
    Display display;
    std::unique_ptr<Batch> batch;
    std::mt19937 engine{std::random_device{}()};
    double accumulator = 0;
    double mouseX = 0, mouseY = 0;
    bool dragging = false;
    bool scrubbing = false;
    bool sliding = false;
    bool restartClock = false;
    bool saveRequested = false;
    int replayStop = 0;
    int steps = 0;
    Clock::duration work{};

    double dt() const { return 1.0 / display.hz; }

    Experiment settings() const { return {cube, tray, display.count, display.hz, display.launchSpeed}; }

    void useExperiment(const Experiment& config) {
        cube = config.cube;
        tray = config.tray;
        if (tray.cornerModulus > 0)
            patchModulus = tray.cornerModulus;
        display.count = config.count;
        display.nextHz = config.hz;
        display.launchSpeed = config.launchSpeed;
    }

    void setFailures(FailedThrows failures) {
        display.failures = std::move(failures);
        display.showTimeouts = display.failures.tilted.empty();
        display.failureIndex = 0;
    }

    void refreshBatch() {
        display.stats = batch->snapshot();
        if (!display.stats.running())
            setFailures(batch->failures());
    }

    void openInspector(StatsAction action) {
        auto& d = display;
        const bool fromBatch = action == StatsAction::batchMax;
        const auto peak = fromBatch ? d.stats.solverPeak : recording.solverPeak();
        const int tick = action == StatsAction::currentTick ? trial.tick : peak.tick;
        if (!tick || (!fromBatch && d.ready)) return;
        dragging = scrubbing = sliding = false;
        auto& view = d.inspector.emplace();
        view.batch = fromBatch;
        view.tick = tick;
        view.expected = action == StatsAction::currentTick ? 0 : peak.iterations;
        view.config = fromBatch ? d.stats.config : recording.settings();
        view.seed = fromBatch ? d.stats.peakSeed : d.seed;
        if (fromBatch)
            view.recording.start(view.config, view.seed, view.scratch);
        else
            view.inspect(recording);
    }

    void navigateInspector(StatsAction action) {
        auto& d = display;
        auto& view = *d.inspector;
        if (action == StatsAction::back) {
            d.inspector.reset();
            restartClock = true;
            return;
        }
        if (view.trace.calls.empty()) return;
        const auto& solve = view.solve();
        const int last = int(solve.passes.size()) - 1;
        const int count = int(solve.contacts.size());
        const int calls = int(view.trace.calls.size());
        switch (action) {
            case StatsAction::prevCall: view.selectCall((view.call + calls - 1) % calls); break;
            case StatsAction::nextCall: view.selectCall((view.call + 1) % calls); break;
            case StatsAction::prevContact: view.contact = (view.contact + count - 1) % count; break;
            case StatsAction::nextContact: view.contact = (view.contact + 1) % count; break;
            case StatsAction::worstContact: view.contact = view.currentPass().worst(); break;
            case StatsAction::toggleChecks: view.checks = !view.checks; break;
            case StatsAction::previous: view.pass = std::max(0, view.pass - 1); break;
            case StatsAction::next: view.pass = std::min(last, view.pass + 1); break;
            case StatsAction::firstPass: view.pass = 0; break;
            case StatsAction::lastPass: view.pass = last; break;
            case StatsAction::replay:
                if (view.batch) {
                    useExperiment(view.config);
                    d.seed = view.seed;
                    d.hz = view.config.hz;
                    d.ready = d.replayingFailure = false;
                    recording = std::move(view.recording);
                }
                d.selected = solve.contacts[view.contact].a;
                d.follow = d.telemetry = true;
                d.showStats = false;
                seek(0, true);
                replayStop = view.tick;
                d.inspector.reset();
                break;
            default: break;
        }
    }

    void statistics(StatsAction action) {
        auto& d = display;
        if (action == StatsAction::toggle) {
            d.inspector.reset();
            d.showStats = !d.showStats;
            dragging = scrubbing = sliding = false;
            d.hoverSum = 0;
            restartClock = true;
        } else if (d.inspector) {
            navigateInspector(action);
        } else if (action == StatsAction::batchMax || action == StatsAction::recordingMax ||
                   action == StatsAction::currentTick) {
            openInspector(action);
        } else if (action == StatsAction::run && !d.stats.running()) {
            auto config = settings();
            config.hz = d.nextHz;
            const unsigned workers = std::clamp(std::thread::hardware_concurrency(), 2u, 32u) - 1;
            try {
                batch = std::make_unique<Batch>(config, engine(), d.throws, workers);
                d.fromCsv = false;
                setFailures({});
                refreshBatch();
                d.statsMessage.clear();
                d.hoverSum = 0;
            } catch (const std::exception&) {
                d.statsMessage = "COULD NOT START BATCH";
            }
        } else if (action == StatsAction::cancel && batch && d.stats.running()) {
            batch->cancel();
            refreshBatch();
        } else if (action == StatsAction::save && batch && !d.stats.running() && d.stats.finished) {
            saveRequested = true;
        } else if (action == StatsAction::tilted || action == StatsAction::timeouts) {
            const bool timeout = action == StatsAction::timeouts;
            if (!(timeout ? d.failures.timeouts : d.failures.tilted).empty() && d.showTimeouts != timeout) {
                d.showTimeouts = timeout;
                d.failureIndex = 0;
            }
        } else if (!d.cases().empty()) {
            const auto size = unsigned(d.cases().size());
            if (action == StatsAction::previous || action == StatsAction::next) {
                d.failureIndex = (d.failureIndex + (action == StatsAction::next ? 1 : size-1)) % size;
            } else if (action == StatsAction::replay) {
                const auto failed = d.cases()[d.failureIndex];
                useExperiment(d.stats.config);
                d.selected = failed.die;
                d.telemetry = d.follow = true;
                d.graphs = d.showStats = false;
                start(failed.seed);
                d.replayingFailure = true;
            }
        }
    }

    // Open native dialogs outside GLFW callbacks. Keep the results available
    // after an error so the user can choose another name or directory.
    void saveResults(GLFWwindow* window) {
        saveRequested = false;
        if (!batch || display.stats.running() || !display.stats.finished) return;
        auto& message = display.statsMessage;
        try {
            std::filesystem::path path = "throws-" + std::to_string(display.stats.seed) + ".csv";
#ifdef _WIN32
            path = chooseCsvPath(window, path);
            if (path.empty()) {
                message = "SAVE CANCELLED";
                return;
            }
#endif
            const auto error = exportCsv(*batch, path);
            if (!error)
                message = "CSV SAVED";
            else if (error == std::errc::file_exists)
                message = "FILE EXISTS / CHOOSE A NEW NAME";
            else if (error == std::errc::permission_denied)
                message = "ACCESS DENIED / CHOOSE ANOTHER FOLDER";
            else
                message = "CSV SAVE FAILED / ERROR " + std::to_string(error.value());
        } catch (const std::exception& e) {
            std::cerr << "CSV export: " << e.what() << '\n';
            message = "CSV SAVE FAILED / RESULTS STILL AVAILABLE";
        }
    }

    void savePoses() {
        for (int i = 0; i < display.count; ++i)
            previous[i] = trial.bodies[i].pose;
    }

    void synchronize() {
        accumulator = 0;
        savePoses();
        restartClock = true;
    }

    void start(std::optional<std::uint32_t> seed = {}) {
        replayStop = 0;
        display.replayingFailure = false;
        display.hz = display.nextHz;
        display.selected = std::min(display.selected, display.count - 1);
        trial = {};
        if (seed) {
            display.seed = *seed;
            recording.start(settings(), *seed, trial);
        } else {
            for (int i = 0; i < display.count; ++i)
                trial.bodies[i].pose.center = {(i - (display.count - 1) * 0.5) * 1.65 * cube.side,
                                               cube.side / 2, 0};
        }
        display.ready = !seed;
        display.paused = false;
        scrubbing = false;
        synchronize();
    }

    void seek(int tick, bool play = false) {
        if (display.ready)
            return;
        replayStop = 0;
        recording.seek(trial, tick);
        display.paused = !play;
        synchronize();
    }

    void compareContact() {
        if (cube.radius == 0)
            return;
        if (tray.cornerModulus > 0)
            patchModulus = tray.cornerModulus;
        tray.cornerModulus = tray.cornerModulus > 0 ? 0 : patchModulus;
        if (display.ready)
            return;
        // Recreate the original launch. The slider and rate selector may
        // already contain different settings for the next random throw.
        auto config = recording.settings();
        config.tray = tray;
        recording.start(config, display.seed, trial);
        replayStop = 0;
        display.replayingFailure = false;
        display.paused = scrubbing = false;
        synchronize();
    }

    void step() {
        if (display.ready)
            return;
        if (trial.tick >= Recording::seconds * display.hz) {
            display.paused = true;
            return;
        }
        savePoses();
        const bool wasSettled = trial.total != 0;
        const auto begin = Clock::now();
        trial.step(settings());
        work += Clock::now() - begin;
        ++steps;
        recording.append(trial);
        // An explicit replay target can be beyond the first complete result.
        const bool atCutoff = display.replayingFailure && trial.tick == batchSeconds * display.hz;
        const bool hold = replayStop ? trial.tick == replayStop : (!wasSettled && trial.total) || atCutoff;
        if (hold || trial.tick == Recording::seconds * display.hz) {
            replayStop = 0;
            display.paused = true;
            synchronize();
        }
    }

    void update(double elapsed, Clock::duration budget = Clock::duration::max()) {
        if (batch && display.stats.running())
            refreshBatch();
        if (display.inspector && display.inspector->loading()) {
            auto& view = *display.inspector;
            const auto begin = Clock::now();
            do {
                view.scratch.step(view.config);
                view.recording.append(view.scratch);
            } while (view.loading() && Clock::now() - begin < budget);
            if (!view.loading()) view.inspect(view.recording);
        }
        if (display.panelOpen())
            return;
        if (restartClock) {
            restartClock = false;
            elapsed = 0;
        }
        if (!display.paused && !display.ready) {
            const auto priorWork = work;
            accumulator += std::min(elapsed, 0.1) * (display.slow ? 0.1 : 1.0);
            while (accumulator >= dt() && !display.paused) {
                accumulator -= dt();
                step();
                // Under load, slow playback and return to input/rendering.
                // Only discard wall-clock backlog. Physics ticks stay consecutive.
                if (work - priorWork >= budget) {
                    accumulator = std::fmod(accumulator, dt());
                    break;
                }
            }
        }
    }

    void draw(GLFWwindow* window) const {
        std::array<Pose, maxDice> poses;
        for (int i = 0; i < display.count; ++i)
            poses[i] = interpolate(previous[i], trial.bodies[i].pose, accumulator / dt());
        if (display.width > 0 && display.height > 0) {
            render(cube, tray, {poses.data(), std::size_t(display.count)}, camera, display,
                   trial, recording);
            glfwSwapBuffers(window);
        }
    }
};

App& appFor(GLFWwindow* window) {
    return *static_cast<App*>(glfwGetWindowUserPointer(window));
}

void key(GLFWwindow* window, int code, int, int action, int) {
    const bool stepping = code == GLFW_KEY_N || code == GLFW_KEY_LEFT || code == GLFW_KEY_RIGHT;
    if (action != GLFW_PRESS && !(action == GLFW_REPEAT && stepping))
        return;
    auto& app = appFor(window);
    if (app.display.inspector && code != GLFW_KEY_M) {
        switch (code) {
            case GLFW_KEY_X:
                if (!app.display.inspector->batch) app.openInspector(StatsAction::recordingMax);
                break;
            case GLFW_KEY_I:
            case GLFW_KEY_ESCAPE: app.statistics(StatsAction::back); break;
            case GLFW_KEY_UP: app.statistics(StatsAction::prevCall); break;
            case GLFW_KEY_DOWN: app.statistics(StatsAction::nextCall); break;
            case GLFW_KEY_LEFT_BRACKET: app.statistics(StatsAction::prevContact); break;
            case GLFW_KEY_RIGHT_BRACKET: app.statistics(StatsAction::nextContact); break;
            case GLFW_KEY_W: app.statistics(StatsAction::worstContact); break;
            case GLFW_KEY_D: app.statistics(StatsAction::toggleChecks); break;
            case GLFW_KEY_LEFT: app.statistics(StatsAction::previous); break;
            case GLFW_KEY_RIGHT: app.statistics(StatsAction::next); break;
            case GLFW_KEY_HOME: app.statistics(StatsAction::firstPass); break;
            case GLFW_KEY_END: app.statistics(StatsAction::lastPass); break;
            case GLFW_KEY_B: app.statistics(StatsAction::replay); break;
        }
        return;
    }
    if (code == GLFW_KEY_M || (app.display.showStats && code == GLFW_KEY_ESCAPE)) {
        app.statistics(StatsAction::toggle);
        return;
    }
    if (app.display.showStats) {
        if (code == GLFW_KEY_I) app.statistics(StatsAction::batchMax);
        if (code == GLFW_KEY_R) app.statistics(StatsAction::recordingMax);
        if (code == GLFW_KEY_T) app.statistics(StatsAction::currentTick);
        if (code == GLFW_KEY_ENTER || code == GLFW_KEY_KP_ENTER)
            app.statistics(StatsAction::run);
        if (code == GLFW_KEY_LEFT) app.statistics(StatsAction::previous);
        if (code == GLFW_KEY_RIGHT) app.statistics(StatsAction::next);
        if (code == GLFW_KEY_UP) app.statistics(StatsAction::tilted);
        if (code == GLFW_KEY_DOWN) app.statistics(StatsAction::timeouts);
        if (code == GLFW_KEY_B) app.statistics(StatsAction::replay);
        return;
    }
    if (code >= GLFW_KEY_1 && code < GLFW_KEY_1 + maxDice) {
        app.display.count = code - GLFW_KEY_0;
        app.start();
        return;
    }
    switch (code) {
        case GLFW_KEY_ESCAPE: glfwSetWindowShouldClose(window, GLFW_TRUE); break;
        case GLFW_KEY_I: app.openInspector(StatsAction::currentTick); break;
        case GLFW_KEY_X: app.openInspector(StatsAction::recordingMax); break;
        case GLFW_KEY_SPACE: app.start(app.engine()); break;
        case GLFW_KEY_EQUAL:
        case GLFW_KEY_KP_ADD: app.display.adjustRate(true); break;
        case GLFW_KEY_MINUS:
        case GLFW_KEY_KP_SUBTRACT: app.display.adjustRate(false); break;
        case GLFW_KEY_B: app.seek(0, true); break;
        case GLFW_KEY_C: app.compareContact(); break;
        case GLFW_KEY_V: app.display.paths = !app.display.paths; break;
        case GLFW_KEY_F: app.display.follow = !app.display.follow; break;
        case GLFW_KEY_LEFT: app.seek(app.trial.tick - 1); break;
        case GLFW_KEY_J:
        case GLFW_KEY_K:
        case GLFW_KEY_LEFT_BRACKET:
        case GLFW_KEY_RIGHT_BRACKET:
            app.seek(app.recording.adjacent(app.trial.tick, code == GLFW_KEY_RIGHT_BRACKET || code == GLFW_KEY_K));
            break;
        case GLFW_KEY_T: app.display.telemetry = !app.display.telemetry; break;
        case GLFW_KEY_G:
            app.display.graphs = !app.display.telemetry || !app.display.graphs;
            app.display.telemetry = true;
            break;
        case GLFW_KEY_TAB:
            app.display.selected = (app.display.selected + 1) % app.display.count;
            app.display.telemetry = true;
            break;
        case GLFW_KEY_R: app.start(); break;
        case GLFW_KEY_S: app.display.slow = !app.display.slow; break;
        case GLFW_KEY_P:
            app.display.paused = !app.display.paused;
            app.synchronize();
            break;
        case GLFW_KEY_RIGHT:
        case GLFW_KEY_N:
            app.display.paused = true;
            app.step();
            app.synchronize();
            break;
        case GLFW_KEY_HOME: app.camera = {}; app.display.follow = false; break;
    }
}

void drag(GLFWwindow* window, double x, double y) {
    auto& app = appFor(window);
    if (app.display.inspector) return;
    if (app.display.showStats) {
        int width, height;
        glfwGetWindowSize(window, &width, &height);
        if (width > 0 && height > 0)
            app.display.hoverSum = sumAt(app.display, x / width, y / height);
        return;
    }
    if (app.scrubbing || app.sliding) {
        int width, height;
        glfwGetWindowSize(window, &width, &height);
        if (width > 0 && height > 0) {
            if (app.sliding)
                adjustLaunchSpeed(app.display, x / width, y / height, true);
            else if (auto t = scrubTick(app.display, app.recording.end(), x / width, y / height, true))
                app.seek(*t);
        }
    } else if (app.dragging) {
        auto& camera = app.camera;
        camera.yaw -= (x - app.mouseX) * 0.006;
        camera.elevation = std::clamp(camera.elevation + (y - app.mouseY) * 0.006, 0.15, 1.54);
    }
    app.mouseX = x;
    app.mouseY = y;
}

void run(GLFWwindow* window, App& app) {
    glfwSetWindowUserPointer(window, &app);
    glfwSetKeyCallback(window, key);
    glfwSetCursorPosCallback(window, drag);
    glfwSetMouseButtonCallback(window, [](GLFWwindow* w, int button, int action, int) {
        if (button == GLFW_MOUSE_BUTTON_LEFT) {
            auto& a = appFor(w);
            glfwGetCursorPos(w, &a.mouseX, &a.mouseY);
            int width, height;
            glfwGetWindowSize(w, &width, &height);
            a.dragging = a.scrubbing = a.sliding = false;
            if (action != GLFW_PRESS || width <= 0 || height <= 0)
                return;
            const double x = a.mouseX / width, y = a.mouseY / height;
            const auto command = statsClick(a.display, x, y);
            if (a.display.panelOpen() || command != StatsAction::none) {
                a.statistics(command);
                return;
            }
            if (contactButtonHit(a.display, x, y)) {
                a.compareContact();
            } else if (adjustLaunchSpeed(a.display, x, y, false)) {
                a.sliding = true;
            } else if (auto t = scrubTick(a.display, a.recording.end(), x, y, false)) {
                a.scrubbing = true;
                a.seek(*t);
            } else {
                a.dragging = !clickOverlay(a.display, x, y);
            }
        }
    });
    glfwSetScrollCallback(window, [](GLFWwindow* w, double, double delta) {
        if (appFor(w).display.panelOpen()) return;
        auto& c = appFor(w).camera;
        c.zoom = std::clamp(c.zoom * std::exp(0.12 * delta), 0.55, 5.0);
    });

    auto last = Clock::now();
    auto sample = last;
    int frames = 0;
    auto& d = app.display;
    while (!glfwWindowShouldClose(window)) {
        if (glfwGetWindowAttrib(window, GLFW_ICONIFIED))
            glfwWaitEventsTimeout(0.02);
        else
            glfwPollEvents();
        if (app.saveRequested)
            app.saveResults(window);
        const auto now = Clock::now();
        app.update(std::chrono::duration<double>(now - last).count(), std::chrono::milliseconds(16));
        last = now;
        glfwGetFramebufferSize(window, &d.width, &d.height);
        app.draw(window);
        if (d.width && d.height)
            ++frames;

        const double seconds = std::chrono::duration<double>(now - sample).count();
        if (seconds >= 0.5) {
            d.fps = frames / seconds;
            d.updatesPerSecond = app.steps / seconds;
            d.microsPerStep = app.steps
                ? std::chrono::duration<double, std::micro>(app.work).count() / app.steps : 0;
            frames = app.steps = 0;
            app.work = {};
            sample = now;
        }
    }
}

// Exercise the real context, framebuffer and application controls without
// waiting for human input. Kept separate from the headless CTest suite.
bool smokeTest(GLFWwindow* window, App& app) {
    glfwSetWindowUserPointer(window, &app);
    auto press = [&](int k) { key(window, k, 0, GLFW_PRESS, 0); };
    auto& d = app.display;
    auto checkDiagnostics = [&] {
        auto& view = *d.inspector;
        const auto& pass = view.currentPass();
        if (view.contact != pass.worst() || view.checks == view.solve().converged) return false;
        app.statistics(statsClick(d,54.5/640,300.0/400));
        if (view.pass != 0) return false;
        app.statistics(statsClick(d,585.25/640,300.0/400));
        if (view.pass + 1 != int(view.solve().passes.size())) return false;
        if (!view.checks) press(GLFW_KEY_D);
        if (!view.checks) return false;
        press(GLFW_KEY_RIGHT_BRACKET);
        app.statistics(statsClick(d,520.0/640,175.0/400)); // closing speed row
        const int closing = pass.worst(&ContactSample::closing);
        if (pass.samples[closing].closing > 0 && view.contact != closing) return false;
        app.draw(window);
        press(GLFW_KEY_W);
        if (view.contact != pass.worst()) return false;
        app.statistics(statsClick(d,425.0/640,344.0/400)); // contact details
        if (view.checks) return false;
        press(GLFW_KEY_RIGHT_BRACKET);
        app.statistics(statsClick(d,345.0/640,344.0/400)); // worst correction
        return view.contact == pass.worst();
    };
    auto inspectBatch = [&] {
        const auto peak = d.stats.solverPeak;
        const int tick = app.trial.tick, end = app.recording.end();
        app.statistics(statsClick(d,225.0/640,358.0/400));
        if (!peak.tick) return !d.inspector;
        if (!d.inspector || d.inspector->seed != d.stats.peakSeed) return false;
        app.update(0, Clock::duration::zero());
        app.draw(window);
        app.update(0);
        if (d.inspector->trace.calls.empty() || d.inspector->tick != peak.tick ||
            int(d.inspector->solve().passes.size()) != peak.iterations) return false;
        if (!checkDiagnostics()) return false;
        app.draw(window);
        std::cout << "Inspected " << peak.iterations << " passes at seed " << d.stats.peakSeed
                  << ", tick " << peak.tick << '\n';
        press(GLFW_KEY_ESCAPE);
        return d.showStats && !d.inspector && app.trial.tick == tick && app.recording.end() == end;
    };
    if (d.fromCsv) {
        glfwGetFramebufferSize(window, &d.width, &d.height);
        std::cout << d.stats.finished << " rows, " << d.failures.tilted.size() << " tilted, "
                  << d.failures.timeouts.size() << " timeouts\n";
        app.draw(window);
        if (!inspectBatch()) return false;
        for (const int category : {GLFW_KEY_UP, GLFW_KEY_DOWN}) {
            if (category == GLFW_KEY_UP ? !d.stats.tilted : !d.stats.timeouts()) continue;
            press(category);
            if (d.cases().empty() || d.showTimeouts != (category == GLFW_KEY_DOWN)) return false;
            press(GLFW_KEY_LEFT);
            if (d.failureIndex != d.cases().size()-1) return false;
            press(GLFW_KEY_RIGHT);
            if (d.failureIndex) return false;
            const auto failed = d.cases().front();
            d.nextHz = 500;
            d.launchSpeed = 1;
            app.statistics(statsClick(d,425.0/640,320.0/400));
            if (d.showStats || !d.follow || !d.telemetry || d.selected != failed.die ||
                d.seed != failed.seed || d.hz != d.stats.config.hz ||
                d.launchSpeed != d.stats.config.launchSpeed ||
                app.tray.cornerModulus != d.stats.config.tray.cornerModulus) return false;
            while (!d.paused && app.trial.tick < batchSeconds*d.hz) app.step();
            std::cout << "Seed " << d.seed << " die " << d.selected+1 << " at tick "
                      << app.trial.tick << " face code " << app.trial.face(d.selected) << '\n';
            if (!d.paused || app.trial.tick != batchSeconds*d.hz ||
                app.trial.face(d.selected) != (d.showTimeouts ? 0 : -1)) return false;
            app.draw(window);
            press(GLFW_KEY_M);
            if (!d.showStats || d.cases().empty() || d.cases()[d.failureIndex].seed != failed.seed)
                return false;
        }
        return glGetError() == GL_NO_ERROR;
    }
    press(GLFW_KEY_SPACE);
    app.update(0);
    app.update(0.01);
    press(GLFW_KEY_P);
    const auto frozen = app.trial.bodies[0].pose.center;
    app.update(0.01);
    if (app.trial.bodies[0].pose.center != frozen)
        return false;
    press(GLFW_KEY_N);
    if (!app.display.paused || app.trial.bodies[0].pose.center == frozen)
        return false;
    press(GLFW_KEY_P);
    press(GLFW_KEY_S);
    app.update(0);
    const int before = app.steps;
    app.update(0.05);
    if (std::abs(app.steps - before - 0.005 * app.display.hz) > 1)
        return false;
    press(GLFW_KEY_R);
    glfwGetFramebufferSize(window, &d.width, &d.height);
    press(GLFW_KEY_I);
    press(GLFW_KEY_X);
    if (!d.ready || !d.width || !d.height || d.panelOpen())
        return false;
    auto draw = [&] {
        render(app.cube, app.tray, {app.previous.data(), std::size_t(d.count)}, app.camera, d,
               app.trial, app.recording);
    };
    draw();
    if (!clickOverlay(d, 0.94, 0.965) || !d.telemetry)
        return false;
    press(GLFW_KEY_TAB);
    if (d.selected != 1 % d.count)
        return false;
    if (!clickOverlay(d, (242.0 + 14 * (d.count - 1)) / 640.0, 17.0 / 400.0)
        || d.selected != d.count - 1)
        return false;
    draw();
    press(GLFW_KEY_T);
    if (d.telemetry)
        return false;
    if (!adjustLaunchSpeed(d, 0.7, 0.965, false) || d.launchSpeed <= 1 || d.launchSpeed >= 10)
        return false;
    adjustLaunchSpeed(d, 1, 0.8, true);
    if (d.launchSpeed != 10)
        return false;
    app.start(5600);
    const auto launch = app.trial.bodies[0].momentum;
    adjustLaunchSpeed(d, 0, 0.8, true);
    if (d.launchSpeed != 1 || app.trial.bodies[0].momentum != launch)
        return false;
    for (int i = 0; i < d.hz / 4; ++i)
        app.step();
    const auto middle = scrubTick(d, app.recording.end(), 0.27, 0.86, false);
    if (!middle || *middle <= 0 || *middle >= app.trial.tick || app.recording.impacts().empty())
        return false;
    app.seek(*middle);
    press(GLFW_KEY_B);
    if (app.trial.bodies[0].momentum != launch)
        return false;
    press(GLFW_KEY_K);
    if (!d.paused || app.trial.impact.impulse <= 0)
        return false;
    const int hit = app.trial.tick;
    const int end = app.recording.end();
    // Both tray buttons work independently of Stats, even when the playback
    // cursor precedes the recording's maximum and a different speed is queued.
    const auto peak = app.recording.solverPeak();
    app.statistics(statsClick(d,125.0/640,385.0/400));
    if (!d.inspector || d.showStats || d.inspector->tick != hit || d.inspector->trace.calls.empty() ||
        d.inspector->config.launchSpeed != 10) return false;
    draw();
    press(GLFW_KEY_ESCAPE);
    if (d.panelOpen() || !d.paused || app.trial.tick != hit || glfwWindowShouldClose(window)) return false;
    app.statistics(statsClick(d,205.0/640,385.0/400));
    if (!d.inspector || d.showStats || d.inspector->tick != peak.tick ||
        d.inspector->actual != peak.iterations) return false;
    if (!checkDiagnostics()) return false;
    app.statistics(statsClick(d,550.0/640,50.0/400));
    if (d.panelOpen() || !d.paused || app.trial.tick != hit || app.recording.end() != end) return false;
    press(GLFW_KEY_P);
    app.update(0);
    press(GLFW_KEY_I);
    app.update(0.1);
    if (!d.inspector || d.inspector->tick != hit || app.trial.tick != hit) return false;
    press(GLFW_KEY_I);
    app.update(0.1);
    if (d.panelOpen() || d.paused || app.trial.tick != hit) return false;
    press(GLFW_KEY_P);
    press(GLFW_KEY_X);
    if (!d.inspector || d.inspector->tick != peak.tick) return false;
    press(GLFW_KEY_B);
    if (d.panelOpen() || d.paused || app.trial.tick || d.launchSpeed != 1) return false;
    while (!d.paused && app.trial.tick < peak.tick) app.step();
    if (!d.paused || app.trial.tick != peak.tick || app.recording.end() != end) return false;
    app.seek(hit);
    // Restore the tray layout from before the explicit follow replay.
    d.follow = d.telemetry = false;
    press(GLFW_KEY_M);
    press(GLFW_KEY_T);
    if (!d.inspector || d.inspector->trace.calls.empty() || d.inspector->tick != hit) return false;
    press(GLFW_KEY_HOME);
    if (d.inspector->pass) return false;
    press(GLFW_KEY_RIGHT);
    if (d.inspector->solve().passes.size() > 1 && d.inspector->pass != 1) return false;
    const int nextCall = (d.inspector->call + 1) % int(d.inspector->trace.calls.size());
    press(GLFW_KEY_DOWN);
    if (d.inspector->call != nextCall) return false;
    const int nextContact = (d.inspector->contact + 1) % int(d.inspector->solve().contacts.size());
    press(GLFW_KEY_RIGHT_BRACKET);
    if (d.inspector->contact != nextContact) return false;
    draw();
    press(GLFW_KEY_ESCAPE);
    press(GLFW_KEY_R);
    if (!d.inspector || d.inspector->tick != app.recording.solverPeak().tick ||
        d.inspector->pass + 1 != app.recording.solverPeak().iterations) return false;
    draw();
    press(GLFW_KEY_M);
    if (d.showStats || d.inspector || app.trial.tick != hit || app.recording.end() != end) return false;
    press(GLFW_KEY_LEFT);
    if (app.trial.tick != hit - 1)
        return false;
    press(GLFW_KEY_RIGHT);
    press(GLFW_KEY_G);
    press(GLFW_KEY_V);
    press(GLFW_KEY_F);
    if (app.trial.tick != hit || !d.graphs || !d.paths || !d.follow)
        return false;
    draw();
    const int recordedHz = d.hz;
    for (int i = 0; i < 10; ++i)
        press(GLFW_KEY_MINUS);
    if (d.nextHz != 500 || d.hz != recordedHz)
        return false;
    clickOverlay(d, 141.0 / 640, 17.0 / 400);
    if (d.nextHz != 1000)
        return false;
    draw();
    press(GLFW_KEY_B);
    if (d.hz != recordedHz || app.trial.bodies[0].momentum != launch)
        return false;
    const double original = app.tray.cornerModulus;
    if (!contactButtonHit(d, 440.0/640, 358.0/400) || contactButtonHit(d, 440.0/640, 343.0/400))
        return false;
    press(GLFW_KEY_C);
    if ((app.cube.radius > 0) != (app.tray.cornerModulus != original) ||
        app.trial.bodies[0].momentum != launch || app.recording.settings().tray.cornerModulus != app.tray.cornerModulus ||
        d.hz != recordedHz || d.nextHz != 1000 || d.launchSpeed != 1 || d.seed != 5600)
        return false;
    draw();
    press(GLFW_KEY_C);
    if (app.tray.cornerModulus != original || app.trial.bodies[0].momentum != launch)
        return false;
    press(GLFW_KEY_SPACE);
    if (d.hz != 1000)
        return false;
    press(GLFW_KEY_HOME);
    press(GLFW_KEY_T);
    press(GLFW_KEY_R);
    for (int i = 0; i < 10; ++i)
        press(GLFW_KEY_EQUAL);
    if (d.hz != 20000)
        return false;
    clickOverlay(d, 57.0 / 640, 17.0 / 400);
    press(GLFW_KEY_MINUS);
    press(GLFW_KEY_MINUS);
    if (d.hz != 10000)
        return false;
    press(GLFW_KEY_SPACE);
    app.update(0);
    app.update(0.1, Clock::duration::zero());
    if (app.trial.tick != 1 || app.recording.end() != 1 || app.accumulator >= app.dt())
        return false;
    // The statistics dialog uses the next settings and leaves playback intact.
    app.statistics(statsClick(d, 500.0/640, 385.0/400));
    if (!d.showStats || d.throws != 1000)
        return false;
    app.statistics(statsClick(d, 138.0/640, 82.0/400));
    if (d.throws != 100)
        return false;
    d.nextHz = 500;
    app.statistics(statsClick(d, 500.0/640, 82.0/400));
    if (!app.batch)
        return false;
    app.batch->wait();
    app.update(0.1);
    if (d.stats.finished != 100 || d.stats.config.hz != 500 || !d.stats.complete ||
        app.trial.tick != 1 || sumAt(d, 0.53, 0.6) != d.count)
        return false;
    draw();
    if (!inspectBatch()) return false;
    press(GLFW_KEY_ESCAPE);
    if (d.showStats || glfwWindowShouldClose(window)) return false;
    press(GLFW_KEY_M);
    press(GLFW_KEY_I);
    app.update(0);
    press(GLFW_KEY_B);
    if (d.showStats || d.inspector || d.seed != d.stats.peakSeed || d.hz != 500 ||
        app.trial.tick != 0 || glfwWindowShouldClose(window))
        return false;
    while (!d.paused && app.trial.tick < d.stats.solverPeak.tick) app.step();
    if (!d.paused || app.trial.solverPeak != d.stats.solverPeak) return false;
    press(GLFW_KEY_R);
    draw();
    float depth = 1;
    glReadPixels(d.width / 2, d.height / 2, 1, 1, GL_DEPTH_COMPONENT, GL_FLOAT, &depth);
    std::cout << glGetString(GL_RENDERER) << " / " << glGetString(GL_VERSION)
              << " / center depth " << depth << '\n';
    return glGetError() == GL_NO_ERROR && depth > 0 && depth < 1;
}
} // namespace

int main(int argc, char** argv) {
    App app;
    bool smoke = false;
    std::optional<std::uint32_t> seed;
    const char* statsFile = nullptr;
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg = argv[i];
        if (arg == "--smoke-test") {
            smoke = true;
            continue;
        }
        if (arg == "--stats-csv" && i + 1 < argc) {
            statsFile = argv[++i];
            continue;
        }
        if (arg == "--radius-mm" && i + 1 < argc && parseRadius(argv[++i], app.cube))
            continue;
        if (arg == "--corner-mpa" && i + 1 < argc && parseCornerModulus(argv[++i], app.tray))
            continue;
        if (arg == "--speed" && i + 1 < argc && parseSpeed(argv[++i], app.display.launchSpeed))
            continue;
        if (arg == "--seed" && i + 1 < argc) {
            const std::string_view value = argv[++i];
            const auto end = value.data() + value.size();
            auto [ptr, error] = std::from_chars(value.data(), end, seed.emplace());
            if (ptr == end && error == std::errc{})
                continue;
        }
        if ((arg == "--hz" || arg == "--dice") && i + 1 < argc) {
            const std::string_view value = argv[++i];
            const auto end = value.data() + value.size();
            int& option = arg == "--hz" ? app.display.nextHz : app.display.count;
            auto [ptr, error] = std::from_chars(value.data(), end, option);
            const bool valid = arg == "--hz" ? option >= 500 && option <= 20000
                                              : option >= 1 && option <= maxDice;
            if (ptr == end && error == std::errc{} && valid)
                continue;
        }
        std::cerr << "Usage: dice_sim [--dice 1..8] [--hz 500..20000] [--radius-mm 0..4] "
                     "[--speed 1..10] [--corner-mpa 0..100000] [--seed uint32] [--stats-csv file] [--smoke-test]\n";
        return 2;
    }
    if (statsFile) {
        try {
            std::ifstream input(statsFile);
            if (!input) throw std::runtime_error("Cannot open statistics file");
            auto saved = readStatsCsv(input);
            app.display.stats = saved.stats;
            app.setFailures(std::move(saved.failures));
            app.useExperiment(saved.stats.config);
            app.display.fromCsv = app.display.showStats = true;
        } catch (const std::exception& e) {
            std::cerr << statsFile << ": " << e.what() << '\n';
            return 1;
        }
    }
    app.start(seed);
    glfwSetErrorCallback([](int, const char* message) { std::cerr << message << '\n'; });
    if (!glfwInit())
        return 1;
    glfwWindowHint(GLFW_VISIBLE, smoke ? GLFW_FALSE : GLFW_TRUE);
    glfwWindowHint(GLFW_SAMPLES, 4);
    auto* window = glfwCreateWindow(1280, 800, "Dice / Rigid body simulator", nullptr, nullptr);
    if (!window) {
        glfwTerminate();
        return 1;
    }
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);
    glfwSetWindowSizeLimits(window, 740, 480, GLFW_DONT_CARE, GLFW_DONT_CARE);
    bool ok = true;
    if (smoke)
        ok = smokeTest(window, app);
    else
        run(window, app);
    glfwDestroyWindow(window);
    glfwTerminate();
    return ok ? 0 : 1;
}
