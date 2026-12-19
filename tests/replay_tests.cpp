#include <dice/batch.hpp>
#include <dice/csv.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <numeric>
#include <random>
#include <sstream>
#include <stdexcept>

namespace {
using namespace dice;

void check(bool valid, const char* message) {
    if (!valid)
        throw std::runtime_error(message);
}

void identical(const Trial& a, const Trial& b, int count) {
    check(a.tick == b.tick && a.total == b.total && a.impactSteps == b.impactSteps &&
          a.pairSteps == b.pairSteps && a.peakImpulse == b.peakImpulse &&
          a.twistTorque == b.twistTorque && a.solverPeak == b.solverPeak,
          "trial counters, solver peak or torque differ");
    check(a.impact.a == b.impact.a && a.impact.b == b.impact.b &&
          a.impact.impulse == b.impact.impulse && a.impact.approach == b.impact.approach &&
          a.impact.normal == b.impact.normal && a.impact.point == b.impact.point,
          "impact differs");
    for (int i = 0; i < count; ++i) {
        const auto& x = a.bodies[i];
        const auto& y = b.bodies[i];
        check(x.pose.center == y.pose.center && x.pose.orientation == y.pose.orientation &&
              x.momentum == y.momentum && x.angularMomentum == y.angularMomentum,
              "reconstructed physical state differs");
        check(a.face(i) == b.face(i), "result differs");
    }
}

void replay(int hz, double radius = Cube{}.radius) {
    Experiment config;
    config.hz = hz;
    config.cube.radius = radius;
    Trial trial;
    Recording recording;
    recording.start(config, 5600, trial);
    const Trial start = trial;
    Trial independent;
    independent.launch(config, 5600);
    identical(trial, independent, config.count);

    Trial first;
    while (!trial.total && trial.tick < 2 * hz) {
        trial.step(config);
        if (trial.impact.impulse > 0 && !first.tick)
            first = trial;
        recording.append(trial);
    }
    const Trial final = trial;
    check(final.total > 0 && final.pairSteps > 0, "no complete group result");
    check(first.tick > 0 && first.impact.approach > config.tray.bounceThreshold,
          "expected impact");
    check(recording.impacts().size() == std::size_t(final.impactSteps), "impact history length");
    check(recording.adjacent(0, true) == first.tick &&
          recording.adjacent(first.tick, false) == 0, "marker navigation");
    recording.seek(trial, -5);
    identical(trial, start, config.count);
    recording.seek(trial, first.tick - 1);
    SolverTrace trace;
    trial.step(config, &trace);
    check(!trace.calls.empty(), "missing impact solve");
    identical(trial, first, config.count);
    recording.seek(trial, final.tick - 1);
    check(!trial.total, "settled too early");
    trial.step(config);
    identical(trial, final, config.count);
    recording.seek(trial, 0);
    while (trial.tick < final.tick) {
        trial.step(config);
        recording.append(trial);
    }
    identical(trial, final, config.count);
    check(recording.end() == final.tick && recording.impacts().size() == std::size_t(final.impactSteps),
          "duplicate frames during replay");
    const auto peak = recording.solverPeak();
    const auto detail = recording.inspect(peak.tick);
    int longest = 0;
    for (const auto& call : detail.calls) {
        longest = std::max(longest, int(call.passes.size()));
        check(!call.contacts.empty() && !call.passes.empty() &&
              (call.converged || int(call.passes.size()) == call.limit), "invalid solver stop");
        for (const auto& pass : call.passes)
            check(pass.samples.size() == call.contacts.size(), "incomplete contact trace");
    }
    check(longest > 0 && longest == peak.iterations && peak == final.solverPeak,
          "incorrect recording maximum");
    check(recording.inspect(0).calls.empty() && recording.inspect(final.tick+1).calls.empty(),
          "inspected outside timeline");
    identical(trial, final, config.count);
    recording.start(config, 0, trial);
    check(!recording.solverPeak().tick, "recording retained previous maximum");
    check(recording.end() == 0 && recording.impacts().empty() && recording.frames().size() == 1,
          "new throw retained old data");
}

// Reconstruct each sweep independently from the accumulated impulses.
void checkFloorPasses(const SolverCall& call, const State& initial, const Experiment& config) {
    const auto& cube = config.cube;
    for (std::size_t p = 0; p < call.passes.size(); ++p) {
        const auto& pass = call.passes[p];
        State body = initial;
        for (std::size_t i = 0; i < call.contacts.size(); ++i) {
            const auto& c = call.contacts[i];
            const auto& s = pass.samples[i];
            const auto previous = p ? call.passes[p-1].samples[i] : ContactSample{};
            const double change = std::hypot(s.load-previous.load, glm::length(s.shear-previous.shear));
            check(std::abs(s.correction - change/cube.mass) < 1e-14, "wrong contact correction");
            const Vec impulse = s.load*c.normal + s.shear;
            body.momentum += impulse;
            body.angularMomentum += glm::cross(c.point-body.pose.center,impulse);
        }
        check(pass.samples[pass.worst()].correction == pass.correction, "wrong limiting contact");
        const double change = mechanicalEnergy(body,config) - mechanicalEnergy(initial,config);
        check(std::abs(pass.kineticChange-change) < 1e-16, "wrong solve energy change");
    }
}

void solverInspection() {
    Experiment config;
    config.count = 8;
    config.hz = 20000;
    Trial live;
    Recording recording;
    recording.start(config,309141831,live);
    while (live.tick < 3700) {
        live.step(config);
        recording.append(live);
    }
    const Trial before = live;
    const auto markers = recording.impacts().size();
    const auto frames = recording.frames().size();
    const auto peak = recording.solverPeak();
    const auto trace = recording.inspect(3682);
    identical(live,before,config.count);
    check(recording.end() == before.tick && markers == recording.impacts().size() &&
          frames == recording.frames().size() && peak == recording.solverPeak(),
          "inspection changed timeline");
    Trial replayed;
    recording.seek(replayed,live.tick);
    identical(replayed,before,config.count);
#ifdef __GLIBCXX__
    // The documented launch uses libstdc++ random distributions.
    check(trace.calls.size() == 2, "expected separate impact and separation solves");
    const auto& hit = trace.calls.front();
    const auto& tail = trace.calls.back();
    check(hit.contacts.size() == 1 && hit.contacts[0].a == 1 && hit.contacts[0].b == 0 &&
          hit.limit == coupledIterationLimit && hit.passes.size() == 16 && hit.converged &&
          tail.passes.size() == 1 && tail.converged && tail.passes[0].samples[0].load == 0,
          "unexpected D2/D1 trace");
    const auto& last = hit.passes.back().samples.front();
    check(std::abs(last.load - 1.215354e-3) < 5e-10 &&
          hit.passes[14].correction >= solverTolerance && hit.passes[15].correction < solverTolerance &&
          std::abs(last.normalSpeed - hit.contacts.front().target) < 1e-8,
          "reference load, velocity or correction differs");
    const auto& free = tail.passes.front().samples.front();
    check(free.normalSpeed > 0 && free.closing == 0 && free.complementarity == 0 &&
          free.frictionResidual == 0 && tail.passes.front().kineticChange == 0,
          "unloaded separation reported as a violation");
#endif

    // Replay the same simultaneous floor contacts at each rate and compare
    // all report fields, including those not retained by Trial.
    for (double modulus : {0.0,10e6}) for (int hz : {500,2000,10000,20000}) {
        config.tray.cornerModulus = modulus;
        std::array<State,1> plain{};
        plain[0].pose.center.y = config.cube.side/2;
        plain[0].momentum = config.cube.mass*Vec(0.5,-1,0.2);
        const State initial = plain[0];
        auto observed = plain;
        SolverTrace passes;
        const auto a = advance(plain,config.cube,config.tray,1.0/hz);
        const auto b = advance(observed,config.cube,config.tray,1.0/hz,&passes);
        check(plain[0].pose.center == observed[0].pose.center &&
              plain[0].pose.orientation == observed[0].pose.orientation &&
              plain[0].momentum == observed[0].momentum &&
              plain[0].angularMomentum == observed[0].angularMomentum &&
              a.strongest.point == b.strongest.point && a.strongest.normal == b.strongest.normal &&
              a.strongest.a == b.strongest.a && a.strongest.b == b.strongest.b &&
              a.strongest.impulse == b.strongest.impulse && a.strongest.approach == b.strongest.approach &&
              a.supported == b.supported && a.twistImpulse == b.twistImpulse &&
              a.diceContact == b.diceContact && a.sweepLimitReached == b.sweepLimitReached &&
              a.maxIterations == b.maxIterations, "observer changed physics or step report");
        check(!passes.calls.empty() && passes.calls.front().contacts.size() == 4 &&
              passes.calls.front().limit == trayIterationLimit, "missing floor manifold");
        checkFloorPasses(passes.calls.front(), initial, config);
    }
}

void cappedSolve() {
#ifdef __GLIBCXX__
    Experiment config;
    config.count = 8;
    config.hz = 10000;
    config.launchSpeed = 3.2;
    Trial live;
    Recording recording;
    recording.start(config,3719865978u,live);
    while (live.tick < 6801) {
        live.step(config);
        recording.append(live);
    }
    check(recording.solverPeak() == SolverPeak{480,6801}, "missing capped solve");
    const auto trace = recording.inspect(6801);
    check(trace.calls.size() == 1, "unexpected call count at limit");
    const auto& call = trace.calls.front();
    check(!call.converged && call.passes.size() == 480 && call.contacts.size() == 31,
          "expected 31 contacts at the coupled limit");
    const auto& last = call.passes.back();
    const auto& contact = call.contacts[last.worst()];
    check(call.passes[438].worst() == 21 && last.worst() == 21 && contact.a == 5 && contact.b == -1 &&
          std::abs(last.correction - 3.214714e-8) < 1e-13 &&
          std::ranges::count_if(last.samples, [](const ContactSample& s) {
              return s.correction >= solverTolerance;
          }) == 8, "wrong limiting contact or correction count");
    check(last.worst(&ContactSample::closing) == 2 && std::abs(last.samples[2].closing-6.83088e-8) < 1e-12 &&
          last.samples[21].closing == 0 && last.samples[21].complementarity > 0 &&
          last.worst(&ContactSample::complementarity) == 2 &&
          std::abs(last.samples[2].complementarity-1.13019e-13) < 1e-18,
          "closing and loaded separation diagnostics disagree");
    check(last.samples[last.worst(&ContactSample::coneExcess)].coneExcess < 1e-20 &&
          last.samples[0].slipSpeed > 0.004 && last.worst(&ContactSample::frictionResidual) == 0 &&
          std::abs(last.samples[0].frictionResidual-2.21497e-10) < 1e-14 &&
          std::abs(last.kineticChange+5.52804e-8) < 1e-13,
          "sliding friction or energy diagnostics disagree");
    Trial replayed;
    recording.seek(replayed,6800);
    SolverTrace observed;
    replayed.step(config,&observed);
    identical(replayed,live,config.count);
#endif
}

void launchSpeed() {
    Experiment config;
    config.count = maxDice;
    Trial normal, fast;
    normal.launch(config, 5600);
    config.launchSpeed = 10;
    fast.launch(config, 5600);
    for (int i = 0; i < maxDice; ++i) {
        const auto& a = normal.bodies[i];
        const auto& b = fast.bodies[i];
        check(b.momentum == a.momentum * Vec(10, 1, 10), "horizontal speed multiplier");
        check(b.angularMomentum == a.angularMomentum, "launch speed changed spin");
    }
    for (int step = 0; step < config.hz; ++step) {
        fast.step(config);
        for (const auto& body : fast.bodies) {
            const auto& p = body.pose.center;
            check(std::abs(p.x) < config.tray.width / 2 && std::abs(p.z) < config.tray.depth / 2
                  && p.y > 0, "fast throw escaped the tray");
        }
    }
}

void energy() {
    Experiment config;
    config.count = 1;
    Trial trial;
    trial.launch(config, 10);
    auto& s = trial.bodies[0];
    const double initial = mechanicalEnergy(s, config);
    for (int i = 0; i < 80; ++i)
        trial.step(config);
    check(initial > 0 && std::abs(mechanicalEnergy(s, config) - initial) < 1e-14,
          "mechanical energy during free flight");
    State resting;
    resting.pose.center.y = config.cube.side / 2;
    check(mechanicalEnergy(resting, config) == 0, "rest energy reference");
}

// Die 3 at 10 s in the original 8-die 20 kHz replay of seed 2885315842
// at 2.7x. Isolate it so every rate starts from the same rolling contact.
State spinningDie() {
    return {
        {{0.12823463927507811, 0.011581740945449935, 0.059256141857469045},
         {0.2922508733295211, 0.23081637775913827, -0.03383190635129274, 0.92745276370762975}},
        {-0.00017290636301396499, -9.6147974571782575e-06, 0.00015908425113289707},
        {1.0156679317242494e-05, -2.9792101341521877e-05, 9.2385603894984028e-06}};
}

void rollingCorner() {
    const State start = spinningDie();
    Experiment config;
    config.count = 1;
    config.tray.cornerModulus = 0; // conservative point-contact reference
    const auto& cube = config.cube;
    const double h = cube.coreHalf();
    auto arm = [&](const State& s) {
        return s.pose.orientation * Vec(-h, h, h) - Vec(0, cube.radius, 0);
    };
    const double initial = mechanicalEnergy(start, config);
    double previous = 1e-9;
    for (int hz : {5000, 10000, 20000}) {
        State s = start;
        double peak = 0;
        for (int i = 0; i < 5 * hz; ++i) {
            const auto report = advance(std::span(&s, 1), cube, config.tray, 1.0 / hz);
            const Vec contact = arm(s);
            const Vec slip = s.momentum / cube.mass +
                             glm::cross(s.angularMomentum / cube.inertia(), contact);
            check(report.supported[0] && std::abs(s.pose.center.y + contact.y) < 1e-10 &&
                  glm::length(slip) < 1e-8, "lost rolling contact");
            peak = std::max(peak, std::abs(mechanicalEnergy(s, config) - initial));
        }
        std::cout << hz << " Hz peak rolling energy error (J): " << peak << '\n';
        check(peak < 0.4 * previous, "rolling energy drift or loss of convergence");
        check(std::abs(glm::dot(start.pose.orientation, s.pose.orientation)) < 0.99,
              "rolling die stopped rotating");
        previous = peak;
    }

    // The rolling constraint must yield to sliding and separation.
    State sliding = start;
    Tray smooth;
    smooth.friction = 0;
    advance(sliding, cube, smooth, 1.0 / 20000);
    check(std::abs(sliding.momentum.x - start.momentum.x) < 1e-16 &&
          std::abs(sliding.momentum.z - start.momentum.z) < 1e-16,
          "frictionless corner changed horizontal momentum");
    State lifting = start;
    const Vec w(150, 0, 0);
    lifting.angularMomentum = cube.inertia() * w;
    lifting.momentum = -cube.mass * glm::cross(w, arm(start));
    const auto report = advance(std::span(&lifting, 1), cube, config.tray, 1.0 / 2000);
    check(!report.supported[0] && lifting.pose.center.y + arm(lifting).y > 0 &&
          lifting.angularMomentum == cube.inertia() * w, "corner pulled back onto floor");
}

void twistConvergence() {
    Experiment config;
    config.count = 1;
    const Cube& cube = config.cube;
    const double h = cube.coreHalf();
    auto energyAfterSecond = [&](int hz) {
        State s = spinningDie();
        double energy = mechanicalEnergy(s, config);
        for (int tick = 0; tick < hz; ++tick) {
            const auto report = advance(std::span(&s, 1), cube, config.tray, 1.0 / hz);
            const Vec arm = s.pose.orientation * Vec(-h, h, h) - Vec(0, cube.radius, 0);
            const Vec slip = s.momentum / cube.mass + glm::cross(s.angularMomentum / cube.inertia(), arm);
            check(report.supported[0] && std::abs(s.pose.center.y + arm.y) < 1e-10 &&
                  glm::length(slip) < 1e-8, "twisting corner lost contact or slipped");
            const double next = mechanicalEnergy(s, config);
            check(next < energy && report.twistImpulse[0] * s.angularMomentum.y < 0,
                  "twisting contact failed to dissipate energy");
            energy = next;
        }
        return energy;
    };
    const double reference = energyAfterSecond(80000);
    double prior = 1e-7;
    for (int hz : {5000, 10000, 20000}) {
        const double error = std::abs(energyAfterSecond(hz) - reference);
        std::cout << hz << " Hz dissipative energy error (J): " << error << '\n';
        check(error < 0.4 * prior, "twisting contact did not converge");
        prior = error;
    }
}

void savedFailures() {
    const std::string header = "seed,dice,hz,status,ticks,impact_steps,pair_contact_steps,"
        "peak_normal_impulse_Ns,total,die_1,die_2,radius_mm,launch_speed\r\n";
    std::istringstream input(header +
        "4294967295,2,20000,complete,10000,1,1,0.01,8,2,6,1.5,2.7\r\n"
        "0,2,20000,tilted,200000,1,1,0.01,,,X,1.5,2.7\r\n"
        "3,2,20000,timeout,200000,1,1,0.01,,3,,1.5,2.7\r\n"
        "5,2,20000,tilted,200000,1,1,0.01,,X,X,1.5,2.7\r\n");
    const auto saved = readStatsCsv(input);
    const auto& failed = saved.failures;
    check(!saved.stats.solverPeak.tick && saved.stats.finished == 4 &&
          saved.stats.complete == 1 && saved.stats.meanSum() == 8 &&
          saved.stats.config.launchSpeed == 2.7 && saved.stats.config.hz == 20000 &&
          saved.stats.config.tray.cornerModulus == 0 &&
          failed.tilted.size() == 2 && failed.timeouts.size() == 1 &&
          failed.tilted[0].seed == 0 && failed.tilted[0].die == 1 &&
          failed.tilted[1].seed == 5 && failed.tilted[1].die == 0 &&
          failed.timeouts[0].seed == 3 && failed.timeouts[0].die == 1,
          "CSV replay candidates or explicit seeds");
    for (const auto* row : {"1,2,2000,complete,5,0,0,0,10,3,7,1.5,1",
                            "1,2,2000,tilted,20000,0,0,0,,2,,1.5,1", "1,2,2000"}) {
        std::istringstream bad(header + row);
        bool rejected = false;
        try { readStatsCsv(bad); } catch (const std::runtime_error&) { rejected = true; }
        check(rejected, "invalid saved throw accepted");
    }
    const auto newHeader = header.substr(0, header.size()-2) + ",corner_mpa\n";
    const std::string row = "1,2,2000,complete,5,0,0,0,8,2,6,1.5,1,10";
    std::istringstream legacy(newHeader + row);
    check(!readStatsCsv(legacy).stats.solverPeak.iterations, "invented peak for older CSV");
    const auto peakHeader = newHeader.substr(0,newHeader.size()-1) + ",max_iterations,max_iterations_tick\n";
    for (const auto* fields : {"481,1", "1,6", "0,1", "2,0", "-1,1", "2,", "2,3,4"}) {
        std::istringstream bad(peakHeader + row + "," + fields);
        bool rejected = false;
        try { readStatsCsv(bad); } catch (const std::runtime_error&) { rejected = true; }
        check(rejected, "invalid solver peak accepted");
    }
    for (const auto* value : {"", "-1", "nan", "100001", "0", "50"}) {
        std::istringstream bad(newHeader + "1,2,2000,complete,5,0,0,0,8,2,6,1.5,1,10\n"
            "2,2,2000,complete,5,0,0,0,8,2,6,1.5,1," + value);
        bool rejected = false;
        try { readStatsCsv(bad); } catch (const std::runtime_error&) { rejected = true; }
        check(rejected, "invalid or mixed contact settings accepted");
    }
}

void statistics() {
    Statistics ties;
    ties.seed = 4294967295u;
    ties.add(0, {{1},1,20,0,0,0,false,{64,10}});
    ties.add(ties.seed, {{},0,20000,0,0,0,true,{64,15}});
    check(ties.peakSeed == ties.seed && ties.solverPeak == SolverPeak{64,15},
          "batch peak ignored unresolved row or seed wrap");
    Statistics stats;
    stats.config.count = 2;
    stats.config.hz = 2000;
    stats.requested = 4;
    stats.add(0, {{1, 6}, 7, 1000});
    stats.add(1, {{3, 6}, 9, 2000});
    stats.add(2, {{5, -1}, 0, 20000, 0, 0, 0, true});
    stats.add(3, {{4, 0}, 0, 20000});
    check(!stats.running() && stats.complete == 2 && stats.tilted == 1 && stats.timeouts() == 1,
          "batch classification");
    check(stats.meanSum() == 8 && stats.meanTime() == 0.75 && stats.sums[7] == 1 &&
          stats.sums[9] == 1 && stats.faces[6] == 2 && !stats.faces[4] && !stats.faces[5],
          "incomplete throw biased summary");

    Experiment config;
    config.hz = 500;
    config.launchSpeed = 2.5;
    config.tray.cornerModulus = 37e6;
    Batch batch(config, 5600, 12, 3);
    batch.wait();
    const auto done = batch.snapshot();
    Batch serial(config,5600,12,1);
    serial.wait();
    const auto reference = serial.snapshot();
    check(reference.solverPeak == done.solverPeak && reference.peakSeed == done.peakSeed,
          "batch maximum changed with worker count");
    check(done.finished == 12 && done.complete && !done.running() &&
          std::accumulate(done.faces.begin(), done.faces.end(), 0u) == 3*done.complete &&
          std::accumulate(done.sums.begin(), done.sums.end(), 0u) == done.complete,
          "parallel histogram totals");
    std::ostringstream csv;
    batch.writeCsv(csv);
    std::istringstream exported(csv.str());
    const auto loaded = readStatsCsv(exported);
    const auto failed = batch.failures();
    check(loaded.stats.faces == done.faces && loaded.stats.sums == done.sums &&
          failed.tilted.size() == done.tilted && failed.timeouts.size() == done.timeouts(),
          "batch replay list or CSV round trip");
    check(csv.str().contains("radius_mm,launch_speed,corner_mpa") && csv.str().contains(",1.5,2.5,37,") &&
          done.solverPeak.iterations > 0 && loaded.stats.solverPeak == done.solverPeak &&
          loaded.stats.peakSeed == done.peakSeed &&
          loaded.stats.config.tray.cornerModulus == config.tray.cornerModulus,
          "missing CSV launch settings");
    auto exportPath = std::filesystem::path(u8"rzuty-kość-");
    exportPath += std::to_string(std::random_device{}()) + ".csv";
    check(bool(exportCsv(batch, exportPath / "test.csv")), "export to a missing folder succeeded");
    check(!exportCsv(batch, exportPath), "export to a Unicode filename failed");
    check(exportCsv(batch, exportPath) == std::errc::file_exists, "export did not reject an existing file");
    {
        std::ifstream saved(exportPath, std::ios::binary);
        std::ostringstream bytes;
        bytes << saved.rdbuf();
        check(bytes.str() == csv.str(), "saved CSV was altered");
    }
    std::filesystem::remove(exportPath);
    Batch interrupted(config, 5600, 100000, 2);
    interrupted.cancel();
    const auto partial = interrupted.snapshot();
    const auto replayable = interrupted.failures();
    check(replayable.tilted.size() + replayable.timeouts.size() == partial.finished - partial.complete,
          "unfinished rows in cancelled batch replay");
    check(partial.cancelled && !partial.running() && partial.finished < partial.requested,
          "cancelled batch did not stop");
}
} // namespace

int main() {
    try {
        energy();
        solverInspection();
        cappedSolve();
        rollingCorner();
        twistConvergence();
        savedFailures();
        statistics();
        launchSpeed();
        for (int hz : {500, 1777, 2000, 4000, 10000, 20000})
            replay(hz);
        replay(2000, 0);
        replay(2000, 0.004);
        std::cout << "Replay and energy checks passed\n";
    } catch (const std::exception& e) {
        std::cerr << "Failure: " << e.what() << '\n';
        return 1;
    }
}
