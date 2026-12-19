#include <dice/renderer.hpp>

#include <GLFW/glfw3.h>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <numbers>
#include <string_view>

namespace dice {
namespace {
constexpr double tau = 2 * std::numbers::pi;
constexpr unsigned ivory = 0xf2f4ec, gold = 0xf6c477, mint = 0x7be6cb, muted = 0x9cbbb8;
constexpr std::array<unsigned, maxDice> colors{
    0xfff9e8, 0xff977e, 0x87ceff, 0xffdb70, 0xb9a0ff, 0x79efc6, 0xffa7da, 0xc3eb72
};

void color(unsigned rgb, double alpha = 1) {
    glColor4ub((rgb >> 16) & 255, (rgb >> 8) & 255, rgb & 255,
               static_cast<GLubyte>(255 * alpha));
}

void vertex(const Vec& p) {
    glVertex3dv(glm::value_ptr(p));
}

void quad(Vec a, Vec b, Vec c, Vec d) {
    glBegin(GL_QUADS);
    vertex(a); vertex(b); vertex(c); vertex(d);
    glEnd();
}

void frame(double x, double z, double y, double width, unsigned tint) {
    color(tint);
    for (double sign : {-1., 1.}) {
        const double a = sign * x, b = sign * (x + width);
        const double c = sign * z, d = sign * (z + width);
        quad({a,y,-z}, {a,y,z}, {b,y,z}, {b,y,-z});
        quad({-b,y,c}, {b,y,c}, {b,y,d}, {-b,y,d});
    }
}

void trayMesh(const Tray& tray) {
    const double x = tray.width / 2, z = tray.depth / 2;
    constexpr double rail = 0.009, top = 0.012;
    const double X = x + rail, Z = z + rail;
    glBegin(GL_QUADS);
    color(0x20665f);
    glVertex3d(-x,0,-z); glVertex3d(x,0,-z);
    color(0x124941);
    glVertex3d(x,0,z); glVertex3d(-x,0,z);
    glEnd();
    frame(x - 0.007, z - 0.007, 0.00001, 0.00038, 0x55877a);
    for (double sign : {-1., 1.}) {
        color(0x172b2b);
        quad({sign*x,0,-z}, {sign*x,top,-z}, {sign*x,top,z}, {sign*x,0,z});
        color(0x233d3a);
        quad({-x,0,sign*z}, {-x,top,sign*z}, {x,top,sign*z}, {x,0,sign*z});
        color(0x19272c);
        quad({sign*X,-rail,-Z}, {sign*X,top,-Z}, {sign*X,top,Z}, {sign*X,-rail,Z});
        color(0x233338);
        quad({-X,-rail,sign*Z}, {-X,top,sign*Z}, {X,top,sign*Z}, {X,-rail,sign*Z});
    }
    frame(x, z, top, rail, 0x415457);
    frame(x, z, top + 0.00001, 0.0009, 0xd5ab6a);
    frame(X - 0.00065, Z - 0.00065, top + 0.00001, 0.00065, 0x667779);
}

void shadow(const Pose& pose, const Cube& cube) {
    const double height = pose.center.y - cube.side / 2;
    const double radius = cube.side * 1.1 + height * 0.2;
    const Vec center{pose.center.x, 0.000025, pose.center.z};
    glDepthMask(GL_FALSE);
    glBegin(GL_TRIANGLE_FAN);
    color(0x020c10, 0.62 / (1 + height * 85));
    vertex(center);
    color(0x020c10, 0);
    for (int i = 0; i <= 48; ++i) {
        const double angle = tau * i / 48;
        vertex(center + radius * Vec(std::cos(angle), 0, std::sin(angle)));
    }
    glEnd();
    glDepthMask(GL_TRUE);
}

// Map a grid on each outer cube face onto the exact spherical offset of
// the core. Adjacent grids share boundary points and shading normals.
void roundedFace(Vec n, Vec u, Vec v, double core, Vec light, Vec rgb) {
    constexpr int steps = 5; // subdivisions per half of a quarter cylinder
    const double radius = 1 - core;
    auto coordinate = [&](int index) {
        return index < 0 ? -core + radius * (index + 1) / steps
                         :  core + radius * index / steps;
    };
    auto point = [&](double x, double y) {
        const Vec outer = n + x * u + y * v;
        const Vec base = glm::clamp(outer, -core, core);
        const Vec normal = glm::normalize(outer - base);
        const Vec shade = rgb * (0.71 + 0.29 * glm::dot(normal, light));
        glColor3dv(glm::value_ptr(shade));
        vertex(base + radius * normal);
    };
    for (int j = -steps-1; j < steps; ++j) {
        glBegin(GL_QUAD_STRIP);
        for (int i = -steps-1; i <= steps; ++i) {
            point(coordinate(i), coordinate(j + 1));
            point(coordinate(i), coordinate(j));
        }
        glEnd();
    }
}

void dieMesh(const Pose& pose, const Cube& cube, unsigned tint) {
    glPushMatrix();
    glTranslated(pose.center.x, pose.center.y, pose.center.z);
    const auto rotation = glm::mat4_cast(pose.orientation);
    glMultMatrixd(glm::value_ptr(rotation));
    const double h = cube.side / 2;
    glScaled(h, h, h);
    const Vec light = glm::conjugate(pose.orientation) * glm::normalize(Vec(-0.45, 1, 0.45));
    const Vec rgb = Vec(tint >> 16, (tint >> 8) & 255, tint & 255) / 255.0;
    const double core = cube.coreHalf() / h;
    const double pipScale = std::min(1.0, core / 0.75);
    for (auto [n, number] : faces) {
        const Vec u = std::abs(n.x) > 0.5 ? Vec(0,0,1) : Vec(1,0,0);
        const Vec v = glm::cross(n, u);
        if (core < 1) {
            roundedFace(n, u, v, core, light, rgb);
        } else {
            const Vec shade = rgb * (0.71 + 0.29 * glm::dot(n, light));
            glColor3dv(glm::value_ptr(shade));
            quad(n-u-v, n+u-v, n+u+v, n-u+v);
        }

        auto pip = [&](int x, int y) {
            const Vec p = n * 1.003 + 0.54 * pipScale * (double(x) * u + double(y) * v);
            const double radius = pipScale * (number == 1 ? 0.235 : 0.145);
            color(number == 1 && tint == colors[0] ? 0xbf382b : 0x172126);
            glBegin(GL_TRIANGLE_FAN);
            vertex(p);
            for (int i = 0; i <= 24; ++i) {
                const double angle = tau * i / 24;
                vertex(p + radius * (std::cos(angle) * u + std::sin(angle) * v));
            }
            glEnd();
        };
        if (number % 2) pip(0, 0);
        if (number >= 2) { pip(-1, -1); pip(1, 1); }
        if (number >= 4) { pip(-1, 1); pip(1, -1); }
        if (number == 6) { pip(-1, 0); pip(1, 0); }
    }
    glPopMatrix();
}

// Five columns per glyph, low bit at the top. One batch for the whole HUD.
constexpr std::string_view alphabet = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ./-+%ms";
constexpr unsigned char font[][5] = {
    {62,65,65,65,62},{0,66,127,64,0},{98,81,73,73,70},{34,65,73,73,54},
    {24,20,18,127,16},{39,69,69,69,57},{62,73,73,73,48},{1,113,9,5,3},
    {54,73,73,73,54},{6,73,73,73,62},
    {126,9,9,9,126},{127,73,73,73,54},{62,65,65,65,34},{127,65,65,34,28},
    {127,73,73,73,65},{127,9,9,9,1},{62,65,73,73,122},{127,8,8,8,127},
    {0,65,127,65,0},{32,64,65,63,1},{127,8,20,34,65},{127,64,64,64,64},
    {127,2,12,2,127},{127,4,8,16,127},{62,65,65,65,62},{127,9,9,9,6},
    {62,65,81,33,94},{127,9,25,41,70},{38,73,73,73,50},{1,1,127,1,1},
    {63,64,64,64,63},{31,32,64,32,31},{63,64,56,64,63},{99,20,8,20,99},
    {3,4,120,4,3},{97,81,73,69,67},{0,96,96,0,0},{96,16,8,4,3},{8,8,8,8,8},
    {8,8,62,8,8},{67,35,16,76,98},{124,4,120,4,120},{72,84,84,84,32}
};

void rect(int x, int y, int w, int h) {
    glVertex2i(x,y); glVertex2i(x+w,y);
    glVertex2i(x+w,y+h); glVertex2i(x,y+h);
}

void label(int x, int y, std::string_view text, unsigned tint, int scale = 1) {
    color(tint);
    for (char c : text) {
        const auto i = alphabet.find(c);
        if (i != alphabet.npos) {
            for (int col = 0; col < 5; ++col)
                for (int row = 0; row < 7; ++row)
                    if (font[i][col] & (1 << row))
                        rect(x + col * scale, y + row * scale, scale, scale);
        }
        x += 6 * scale;
    }
}

constexpr int panelWidth = 218;

int uiScale(const Display& d) {
    return std::max(1, std::min(d.width / 600, d.height / 340));
}

constexpr int footer = 72;
constexpr int inspectLeft = 90, peakLeft = 170, inspectWidth = 74;
constexpr int speedStart = 332, speedMargin = 178;
constexpr double speedRange = 9.0; // 1x through 10x
constexpr int trackStart = 128;
constexpr int trackMargin = 138;
constexpr int contactWidth = 136;

// Resample the recorded series onto a fixed-width display grid. Each column
// covers the change since its predecessor so steep collision jumps stay visible.
void graphs(const Display& d, int left, int h, const Experiment& config,
            const Trial& trial, const Recording& recording) {
    constexpr int width = panelWidth - 24;
    const int row = (h - footer - 90) / 3;
    const int end = std::max(d.hz, recording.end());
    const auto samples = d.ready ? std::span<const Trial>{} : recording.frames();
    const int cursor = width * trial.tick / end;
    const int last = samples.empty() ? 0 : width * samples.back().tick / end;
    char text[64];
    auto plot = [&](int index, const char* title, unsigned tint, auto read) {
        const int x = left + 12, y = 76 + row * index, height = row - 25;
        std::array<double, width + 1> values{};
        double peak = 0;
        for (const auto& frame : samples) {
            const int column = width * frame.tick / end;
            const double value = read(frame);
            values[column] = std::max(values[column], value);
            peak = std::max(peak, value);
        }
        label(x, y, title, tint);
        std::snprintf(text, sizeof(text), "%8.4f", read(trial));
        label(x + width - 48, y, text, ivory);
        color(0x0d1a21);
        rect(x, y+13, width, height);
        color(0x2d464b);
        rect(x, y+13+height/2, width, 1);
        rect(x, y+13+height, width, 1);
        if (!samples.empty()) {
            int before = 0;
            color(tint);
            for (int i = 0; i <= last; ++i) {
                const int next = int(std::round(values[i] * (height-1) / std::max(peak, 1e-12)));
                if (i == 0) before = next;
                rect(x+i, y+13+height-std::max(before, next), 1, std::abs(next-before)+1);
                before = next;
            }
            color(ivory, 0.65);
            rect(x+cursor, y+13, 1, height);
        }
    };
    plot(0, "SPEED  M/S", colors[d.selected], [&](const Trial& frame) {
        return glm::length(frame.bodies[d.selected].momentum) / config.cube.mass;
    });
    plot(1, "SPIN  RAD/S", gold, [&](const Trial& frame) {
        return glm::length(frame.bodies[d.selected].angularMomentum) / config.cube.inertia();
    });
    plot(2, "ALL DICE ENERGY  J", mint, [&](const Trial& frame) {
        double energy = 0;
        for (int i = 0; i < d.count; ++i)
            energy += mechanicalEnergy(frame.bodies[i], config);
        return energy;
    });
    if (config.tray.cornerModulus > 0 && config.cube.radius > 0)
        std::snprintf(text, sizeof(text), "TWIST %+.2E NM    %6.3f S", trial.twistTorque[d.selected], double(end) / d.hz);
    else
        std::snprintf(text, sizeof(text), "0 S      AUTO SCALE     %6.3f S", double(end) / d.hz);
    label(left + 12, h-footer-13, text, muted);
}

void telemetry(const Display& d, int w, int h, const Cube& cube, const Tray& tray,
               const Trial& trial, const Recording& recording) {
    const auto& s = trial.bodies[d.selected];
    const int left = w - panelWidth;
    const unsigned accent = colors[d.selected];
    color(0x132229);
    rect(left, 34, panelWidth, h - 34 - footer);
    color(accent);
    rect(left, 34, panelWidth, 2);
    char text[64];
    std::snprintf(text, sizeof(text), "DIE %d", d.selected + 1);
    label(left + 10, 48, text, accent, 2);
    label(w - 132, 52, "TAB NEXT", muted);
    color(0x254942);
    rect(w-74, 46, 63, 18);
    label(w-66, 52, d.graphs ? "G VALUES" : "G GRAPHS", mint);
    if (d.graphs) {
        graphs(d, left, h, {cube, tray, d.count, d.hz}, trial, recording);
        return;
    }
    label(left + 37, 76, "X          Y          Z", mint);
    int y = 93;
    auto vectorRow = [&](const char* title, Vec v, bool scientific = false) {
        label(left + 10, y, title, muted);
        for (int i = 0; i < 3; ++i) {
            std::snprintf(text, sizeof(text), scientific ? "% .3E" : "% 9.5f", v[i]);
            label(left + 12 + i * 66, y + 12, text, ivory);
        }
        y += std::min(31, (h - footer - 93) / 7);
    };
    vectorRow("POSITION  M", s.pose.center);
    vectorRow("VELOCITY  M/S", s.momentum / cube.mass);
    vectorRow("ROTATION  DEG", glm::degrees(glm::eulerAngles(s.pose.orientation)));
    vectorRow("ANGULAR VELOCITY  RAD/S", s.angularMomentum / cube.inertia());
    vectorRow("MOMENTUM  KG M/S", s.momentum, true);
    vectorRow("ANGULAR MOMENTUM  KG M2/S", s.angularMomentum, true);
    const auto& q = s.pose.orientation;
    std::snprintf(text, sizeof(text), "QUATERNION  W % .5f", q.w);
    vectorRow(text, {q.x, q.y, q.z});
    if (h >= 395) {
        const double energy = mechanicalEnergy(s, {cube, tray});
        std::snprintf(text, sizeof(text), "MECHANICAL ENERGY   %.4E J", energy);
        label(left + 10, y, text, accent);
    }
}

void timeline(const Display& d, int w, int h, const Trial& trial, const Recording& recording,
              const Cube& cube, const Tray& tray) {
    const int top = h - footer;
    const int width = w - trackStart - trackMargin;
    color(0x132229);
    rect(0, top, w, footer - 29);
    char text[80];
    if (d.ready) {
        label(14, top + 11, "THROW WITH SPACE", mint);
        label(14, top + 26, "1-8 DICE  R RESET", ivory);
        label(trackStart, top + 11, "DRAG TIMELINE TO INSPECT IMPACTS", muted);
        label(trackStart, top + 26, "B REPLAY   ARROWS STEP", ivory);
    } else {
        const int end = std::max(d.hz, recording.end());
        auto x = [&](int tick) { return trackStart + int(double(width) * tick / end); };
        std::snprintf(text, sizeof(text), "%.5f S", double(trial.tick) / d.hz);
        label(14, top + 8, text, ivory);
        std::snprintf(text, sizeof(text), "SEED %u", unsigned(d.seed));
        label(14, top + 26, text, muted);
        color(0x293f47);
        rect(trackStart, top + 15, width, 3);
        color(0x567777);
        rect(trackStart, top + 15, x(recording.end()) - trackStart, 3);
        color(mint);
        rect(trackStart, top + 15, x(trial.tick) - trackStart, 3);
        for (const auto& event : recording.impacts()) {
            const int height = 4 + int(std::min(10.0, event.impact.impulse * 2000));
            color(event.impact.b < 0 ? gold : 0xff8071);
            rect(x(event.tick), top + 16 - height, 1, height);
        }
        color(ivory);
        rect(x(trial.tick)-1, top+5, 3, 17);
        const auto& hit = trial.impact;
        if (hit.impulse > 0) {
            if (hit.b < 0)
                std::snprintf(text, sizeof(text), "D%d / TRAY   %.3f M/S   %.3E NS",
                              hit.a+1, hit.approach, hit.impulse);
            else
                std::snprintf(text, sizeof(text), "D%d / D%d   %.3f M/S   %.3E NS",
                              hit.a+1, hit.b+1, hit.approach, hit.impulse);
            label(trackStart, top+26, text, ivory);
        } else {
            label(trackStart, top+26, "DICE", 0xff8071);
            label(trackStart+36, top+26, "TRAY", gold);
            label(trackStart+75, top+26, "SEEK   B REPLAY", muted);
        }
    }
    const int left = w - trackMargin - contactWidth;
    color(cube.radius == 0 ? 0x1b2b31 : 0x254942);
    rect(left, top+22, contactWidth, 16);
    if (cube.radius == 0)
        std::snprintf(text, sizeof(text), "SHARP CORNERS");
    else if (tray.cornerModulus == 0)
        std::snprintf(text, sizeof(text), "POINT / C %s", d.ready ? "TOGGLE" : "COMPARE");
    else
        std::snprintf(text, sizeof(text), "%.0f MPA / C %s", tray.cornerModulus / 1e6,
                      d.ready ? "TOGGLE" : "COMPARE");
    label(left + contactWidth/2 - 3*int(std::string_view(text).size()), top+26, text,
          cube.radius == 0 ? muted : mint);
    color(d.paths ? mint : 0x254942);
    rect(w-122, top+6, 50, 16);
    label(w-115, top+11, "V PATH", d.paths ? 0x0b141a : mint);
    color(d.follow ? mint : 0x254942);
    rect(w-68, top+6, 58, 16);
    label(w-63, top+11, "F FOLLOW", d.follow ? 0x0b141a : mint);
    label(w-120, top+26, "J / K   JUMP IMPACT", muted);
}

constexpr std::array rates{500, 1000, 2000, 4000, 5000, 8000, 10000, 12000, 16000, 20000};
constexpr int minusX = 48, plusX = 132, buttonSize = 18, diceX = 237;

void rateControl(const Display& d) {
    auto button = [](int x, const char* symbol, bool enabled) {
        color(enabled ? 0x254942 : 0x16262d);
        rect(x, 8, buttonSize, buttonSize);
        label(x + 6, 14, symbol, enabled ? mint : 0x52636a);
    };
    button(minusX, "-", d.nextHz > rates.front());
    button(plusX, "+", d.nextHz < rates.back());
    const bool pending = d.hz != d.nextHz;
    char text[24];
    std::snprintf(text, sizeof(text), "%d HZ", d.hz);
    label(99 - int(std::string_view(text).size()) * 3, pending ? 7 : 14, text, mint);
    if (pending) {
        std::snprintf(text, sizeof(text), "NEXT %d", d.nextHz);
        label(99 - int(std::string_view(text).size()) * 3, 20, text, gold);
    }
}

constexpr int statsWidth = 564, statsHeight = 340;
constexpr int sumLeft = 298, sumWidth = 244, sumBase = 249;
constexpr std::array sizes{100u, 1000u, 10000u, 100000u};

constexpr int plotLeft = 16, plotTop = 248, plotWidth = 532, plotHeight = 44;
constexpr int poseLeft = 16, poseTop = 74, poseWidth = 200, poseHeight = 134;
constexpr unsigned coral = 0xff836b, blue = 0x87ceff;

struct ConvergenceCheck {
    const char* name;
    double ContactSample::*metric;
};
constexpr ConvergenceCheck checks[] = {
    {"CORRECTION  m/s", &ContactSample::correction},
    {"CLOSING  m/s", &ContactSample::closing},
    {"COMPLEMENTARITY  J", &ContactSample::complementarity},
    {"CONE EXCESS  N s", &ContactSample::coneExcess},
    {"FRICTION ERROR  m/s", &ContactSample::frictionResidual}
};
constexpr int checkTop = 124, checkHeight = 14;

void convergenceChecks(int x, int y, const Inspector& view) {
    const auto& pass = view.currentPass();
    char text[80];
    label(x+232,y+112,"CLICK ROW TO JUMP",muted);
    label(x+362,y+112,"SELECTED",blue);
    label(x+434,y+112,"MAXIMUM",mint);
    label(x+504,y+112,"CONTACT",muted);
    for (int i = 0; i < int(std::size(checks)); ++i) {
        const auto [name, metric] = checks[i];
        const int worst = pass.worst(metric);
        const double maximum = pass.samples[worst].*metric;
        const int top = y + checkTop + i*checkHeight;
        color(i%2 ? 0x102027 : 0x0b161c);
        rect(x+224,top,324,checkHeight);
        label(x+232,top+4,name,ivory);
        std::snprintf(text,sizeof(text),"%.3E",pass.samples[view.contact].*metric);
        label(x+362,top+4,text,blue);
        std::snprintf(text,sizeof(text),"%.3E",maximum);
        label(x+434,top+4,text,mint);
        std::snprintf(text,sizeof(text),"C%d",worst+1);
        label(x+504,top+4,maximum > 0 ? text : "-",maximum > 0 ? mint : muted);
    }
    const double previous = view.pass ? view.solve().passes[view.pass-1].kineticChange : 0;
    std::snprintf(text,sizeof(text),"KINETIC CHANGE  J    PASS %+.4E",pass.kineticChange-previous);
    label(x+232,y+201,text,ivory);
    std::snprintf(text,sizeof(text),"SINCE CALL START %+.4E",pass.kineticChange);
    label(x+358,y+215,text,ivory);
}

void convergencePlot(int x, int y, const Inspector& view) {
    const auto& passes = view.solve().passes;
    const auto& selected = view.currentPass();
    // Keep the stopping line visible even for a single zero pass.
    double peak = solverTolerance * 10;
    for (const auto& pass : passes) peak = std::max(peak, pass.correction);
    const double low = solverTolerance * 0.01;
    auto row = [&](double value) {
        return y + plotTop + plotHeight - 1 -
            int((plotHeight-1) * std::log(std::max(value,low)/low) / std::log(peak/low));
    };
    char text[100];
    label(x+plotLeft,y+234,"CORRECTION / MASS  m/s  LOG",muted);
    std::snprintf(text,sizeof(text),"MAX C%d %.3E",selected.worst()+1,selected.correction);
    label(x+192,y+234,text,mint);
    std::snprintf(text,sizeof(text),"C%d %.3E",view.contact+1,selected.samples[view.contact].correction);
    label(x+310,y+234,text,blue);
    std::snprintf(text,sizeof(text),"STOP BELOW %.0E m/s",solverTolerance);
    label(x+410,y+234,text,gold);
    color(0x0b161c);
    rect(x+plotLeft,y+plotTop,plotWidth,plotHeight);
    color(gold);
    rect(x+plotLeft,row(solverTolerance),plotWidth,1);
    const int last = int(passes.size()) - 1;
    auto column = [&](int pass) {
        return x + plotLeft + (last ? (pass * (plotWidth-1) + last/2) / last : plotWidth/2);
    };
    auto curve = [&](unsigned tint, auto value) {
        color(tint);
        for (int i = 1; i <= last; ++i) {
            const int from = column(i-1), to = column(i);
            const int start = row(value(passes[i-1])), end = row(value(passes[i]));
            int previous = start;
            for (int col = from; col <= to; ++col) {
                const int next = start + (end-start)*(col-from)/(to-from);
                rect(col,std::min(previous,next),1,std::abs(next-previous)+1);
                previous = next;
            }
        }
        rect(column(view.pass)-2,row(value(selected))-2,5,5);
    };
    color(ivory,0.65);
    rect(column(view.pass),y+plotTop,1,plotHeight);
    curve(blue,[&](const SolverPass& pass) { return pass.samples[view.contact].correction; });
    curve(mint,[](const SolverPass& pass) { return pass.correction; });
}

void contactDetails(int x, int y, const Inspector& view) {
    char text[80];
    const auto& c = view.solve().contacts[view.contact];
    const auto& s = view.currentPass().samples[view.contact];
    color(0x0e1a21);
    rect(x+224,y+111,324,82);
    auto metric = [&](int left, int top, const char* title, double value, const char* format) {
        label(x+left,y+top,title,muted);
        std::snprintf(text,sizeof(text),format,value);
        label(x+left,y+top+14,text,ivory);
    };
    const double shear = glm::length(s.shear);
    const double capacity = view.config.tray.friction*s.load;
    metric(232,120,"NORMAL mN s",1000*s.load,"%.6f");
    metric(342,120,"FRICTION mN s",1000*shear,"%.6f");
    metric(452,120,"FRICTION USED",capacity > 0 ? 100*shear/capacity : 0,"%.2f%%");
    metric(232,160,"TARGET m/s",c.target,"%.5E");
    metric(342,160,"NORMAL m/s",s.normalSpeed,"%.5E");
    metric(452,160,"SLIDE m/s",s.slipSpeed,"%.5E");
    std::snprintf(text,sizeof(text),"NORMAL SPEED ERROR   %+.5E m/s",s.normalSpeed-c.target);
    label(x+232,y+205,text,ivory);
}

void inspectorPanel(const Inspector& view, int x, int y, auto button) {
    char text[100];
    label(x+16,y+14,"SOLVER INSPECTOR",ivory,2);
    button(476,11,72,"ESC BACK",false);
    std::snprintf(text,sizeof(text),"%s   SEED %u   %d HZ",view.batch ? "BATCH" : "TRAY",
                  unsigned(view.seed),view.config.hz);
    label(x+220,y+10,text,muted);
    std::snprintf(text,sizeof(text),"TICK %d   %.5f S",view.tick,view.tick*view.config.dt());
    label(x+220,y+24,text,mint);
    if (!view.loading() && view.expected && view.expected != view.actual) {
        std::snprintf(text,sizeof(text),"REPLAY DIFFERS FROM SAVED MAX OF %d",view.expected);
        label(x+16,y+319,text,gold);
    } else if (!view.trace.calls.empty()) {
        label(x+16,y+319,"UP/DOWN CALL   BRACKETS CONTACT   HOME/END",muted);
    }
    if (view.loading() || view.trace.calls.empty()) {
        std::snprintf(text,sizeof(text),"REBUILDING THROW   %d / %d TICKS",view.scratch.tick,view.tick);
        label(x+16,y+150,view.loading() ? text : "NO SOLVER PASSES AT THIS TICK",gold);
        if (!view.batch)
            label(x+16,y+168,"ESC BACK THEN J / K TO JUMP TO A RECORDED IMPACT",muted);
        return;
    }
    const auto& call = view.solve();
    const auto& c = call.contacts[view.contact];
    auto selector = [&](int left, int right, const char* name, int index, int size, bool wrap) {
        button(left,42,20,"-",false,size>1 && (wrap || index>0));
        button(right-20,42,20,"+",false,size>1 && (wrap || index+1<size));
        std::snprintf(text,sizeof(text),"%s %d/%d",name,index+1,size);
        label(x+(left+right)/2-int(std::string_view(text).size())*3,y+49,text,ivory);
    };
    selector(16,164,"CALL",view.call,int(view.trace.calls.size()),true);
    selector(180,356,"CONTACT",view.contact,int(call.contacts.size()),true);
    selector(372,548,"PASS",view.pass,int(call.passes.size()),false);

    label(x+16,y+215,"NORMAL",gold);
    label(x+76,y+215,"IMPULSE",coral);
    label(x+141,y+215,"CONE",blue);
    char other[12] = "TRAY";
    if (c.b >= 0) std::snprintf(other,sizeof(other),"D%d",c.b+1);
    std::snprintf(text,sizeof(text),"D%d / %s   XYZ mm   %.3f   %.3f   %.3f",c.a+1,other,
                  c.point.x*1000,c.point.y*1000,c.point.z*1000);
    label(x+232,y+78,text,ivory);
    const auto remaining = std::ranges::count_if(view.currentPass().samples, [](const ContactSample& s) {
        return s.correction >= solverTolerance;
    });
    std::snprintf(text,sizeof(text),"%s  %d/%d",call.converged ? "CONVERGED" : "LIMIT REACHED",
                  int(call.passes.size()),call.limit);
    label(x+232,y+96,text,call.converged ? mint : gold);
    std::snprintf(text,sizeof(text),"THIS PASS  %d AT OR ABOVE TOL",int(remaining));
    label(x+374,y+96,text,remaining ? gold : mint);
    if (view.checks) convergenceChecks(x,y,view);
    else contactDetails(x,y,view);
    convergencePlot(x,y,view);
    label(x+16,y+302,"LEFT/RIGHT STEP PASS   CLICK GRAPH TO SEEK",muted);
    button(280,304,68,"W WORST",false);
    button(354,304,76,view.checks ? "D CONTACT" : "D CHECKS",false);
    button(436,304,112,"B REPLAY TO TICK",true);
}

void statisticsPanel(const Display& d, int w, int h, const Cube& cube, const Tray& tray,
                     const Trial& trial, const Recording& recording) {
    const auto& s = d.stats;
    const bool running = s.running();
    const int x = (w-statsWidth)/2, y = (h-statsHeight)/2;
    char text[100];
    auto button = [&](int left, int top, int width, std::string_view title,
                      bool selected, bool enabled = true) {
        color(!enabled ? 0x1b2b31 : selected ? mint : 0x254942);
        rect(x+left, y+top, width, 20);
        label(x+left+width/2-int(title.size())*3, y+top+7, title,
              !enabled ? 0x607a7d : selected ? 0x0b141a : mint);
    };
    color(0x030a0f, 0.79);
    rect(0,0,w,h);
    color(0x132229);
    rect(x,y,statsWidth,statsHeight);
    color(mint);
    rect(x,y,statsWidth,2);
    if (d.inspector) {
        inspectorPanel(*d.inspector,x,y,button);
        return;
    }
    label(x+16,y+14,"THROW STATISTICS",ivory,2);
    button(476,11,72,"ESC CLOSE",false);
    std::snprintf(text,sizeof(text),"NEXT  %dD6  %d HZ  %.1fX  %.2G MM",d.count,d.nextHz,
                  d.launchSpeed,cube.radius*1000);
    label(x+220,y+10,text,muted);
    auto contact = [](char* dst, std::size_t size, const Cube& c, const Tray& t) {
        if (c.radius == 0 || t.cornerModulus == 0)
            std::snprintf(dst,size,"POINT");
        else
            std::snprintf(dst,size,"%.0f MPA",t.cornerModulus / 1e6);
    };
    char next[20], current[20];
    contact(next,sizeof(next),cube,tray);
    contact(current,sizeof(current),s.config.cube,s.config.tray);
    std::snprintf(text,sizeof(text),"TIP   %s",next);
    label(x+220,y+23,text,mint);
    if (s.requested) {
        std::snprintf(text,sizeof(text),"RUN TIP  %s",current);
        label(x+344,y+23,text,muted);
    }
    label(x+16,y+49,"THROWS",muted);
    for (int i=0; i<int(sizes.size()); ++i) {
        std::snprintf(text,sizeof(text),"%u",sizes[i]);
        button(69+75*i,42,70,text,d.throws==sizes[i],!running || d.throws==sizes[i]);
    }
    button(377,42,171,running ? "CANCEL RUN" : "RUN   /   ENTER",true);

    color(0x0e1a21);
    rect(x,y+72,statsWidth,74);
    const char* status = running ? "RUNNING" : s.cancelled ? "CANCELLED" : "FINISHED";
    if (d.fromCsv) {
        std::snprintf(text,sizeof(text),"CSV   %u THROWS   %dD6   %d HZ   %.1fX   %.2G MM",
                      s.finished,s.config.count,s.config.hz,s.config.launchSpeed,s.config.cube.radius*1000);
        label(x+16,y+81,text,ivory);
    } else if (s.requested) {
        std::snprintf(text,sizeof(text),"%s  %u / %u   %.1f S   %.1f THROWS/S",status,
                      s.finished,s.requested,s.seconds,s.seconds > 0 ? s.finished/s.seconds : 0);
        label(x+16,y+81,text,s.cancelled ? gold : ivory);
        std::snprintf(text,sizeof(text),"%dD6  %d HZ  %.1fX  SEED %u",s.config.count,s.config.hz,
                      s.config.launchSpeed,unsigned(s.seed));
        label(x+548-6*int(std::string_view(text).size()),y+81,text,muted);
    } else {
        label(x+16,y+81,"READY   /   RUN USES THE NEXT THROW SETTINGS",ivory);
    }
    color(0x293f47);
    rect(x+16,y+96,532,3);
    if (s.requested) {
        color(s.cancelled ? gold : mint);
        rect(x+16,y+96,int(532.0*s.finished/s.requested),3);
    }
    auto metric = [&](int left, const char* title, unsigned tint, const char* value) {
        label(x+left,y+107,title,muted);
        label(x+left,y+121,value,tint,2);
    };
    std::snprintf(text,sizeof(text),"%u",s.complete);
    metric(16,"COMPLETE",mint,text);
    std::snprintf(text,sizeof(text),"%u",s.tilted);
    metric(124,"TILTED",gold,text);
    std::snprintf(text,sizeof(text),"%u",s.timeouts());
    metric(228,"TIMEOUT",gold,text);
    std::snprintf(text,sizeof(text),"%.2f",s.meanSum());
    metric(332,"MEAN SUM",ivory,s.complete ? text : "-");
    std::snprintf(text,sizeof(text),"%.3f S",s.meanTime());
    metric(445,"MEAN SETTLE",ivory,s.complete ? text : "-");

    label(x+16,y+159,"FACE COUNTS",ivory);
    label(x+163,y+159,"16.67% REFERENCE",muted);
    const unsigned dice = s.complete*s.config.count;
    const double scale = 136.0/std::max(1.0,std::max(dice/4.0,double(std::ranges::max(s.faces))));
    for (int face=1; face<=6; ++face) {
        const int row = y+177+15*(face-1);
        color(ivory);
        rect(x+16,row-2,11,11);
        const char digit = char('0'+face);
        label(x+19,row,std::string_view(&digit,1),0x0b141a);
        color(0x293f47);
        rect(x+35,row,136,7);
        color(mint);
        rect(x+35,row,int(std::round(scale*s.faces[face])),7);
        if (dice) {
            color(gold);
            rect(x+35+int(scale*dice/6),row-2,1,11);
            std::snprintf(text,sizeof(text),"%6u  %6.2f%%",s.faces[face],100.0*s.faces[face]/dice);
            label(x+180,row,text,ivory);
        }
    }
    label(x+sumLeft,y+159,"SUM COUNTS",ivory);
    const int first = s.requested ? s.config.count : d.count;
    const int bins = 5*first+1;
    const unsigned peak = std::max(1u,std::ranges::max(s.sums));
    if (d.hoverSum && s.complete) {
        std::snprintf(text,sizeof(text),"SUM %d   %u   %.2f%%",d.hoverSum,s.sums[d.hoverSum],
                      100.0*s.sums[d.hoverSum]/s.complete);
        label(x+sumLeft+sumWidth-6*int(std::string_view(text).size()),y+159,text,gold);
    } else {
        label(x+sumLeft+124,y+159,"HOVER BARS FOR COUNT",muted);
    }
    color(0x0e1a21);
    rect(x+sumLeft,y+174,sumWidth,sumBase-174);
    for (int i=0; i<bins; ++i) {
        const int left = x+sumLeft+i*sumWidth/bins;
        const int width = (i+1)*sumWidth/bins-i*sumWidth/bins;
        const int sum = first+i;
        const int height = s.sums[sum] ? std::max(1,int(73.0*s.sums[sum]/peak)) : 0;
        color(sum==d.hoverSum ? gold : 0x87ceff);
        rect(left+1,y+sumBase-height,width-2,height);
        if (bins <= 16 || i%5 == 0) {
            std::snprintf(text,sizeof(text),"%d",sum);
            label(left+width/2-(sum<10 ? 3 : 6),y+255,text,muted);
        }
    }
    color(0x0e1a21);
    rect(x,y+277,statsWidth,39);
    if (d.cases().empty()) {
        label(x+16,y+293,d.statsMessage.empty() ? "CHARTS USE COMPLETE THROWS ONLY   /   10 S LIMIT PER THROW"
                                                  : d.statsMessage,muted);
    } else {
        const auto failed = d.cases()[d.failureIndex];
        button(16,280,58,"TILTED",!d.showTimeouts,!d.failures.tilted.empty());
        button(78,280,62,"TIMEOUT",d.showTimeouts,!d.failures.timeouts.empty());
        button(148,280,20,"-",false,d.cases().size()>1);
        std::snprintf(text,sizeof(text),"%u/%u",d.failureIndex+1,unsigned(d.cases().size()));
        label(x+209-int(std::string_view(text).size())*3,y+287,text,ivory);
        button(250,280,20,"+",false,d.cases().size()>1);
        std::snprintf(text,sizeof(text),"DIE %d",failed.die+1);
        label(x+284,y+287,text,colors[failed.die]);
        button(332,280,110,"B REPLAY",true);
        std::snprintf(text,sizeof(text),"SEED %u",unsigned(failed.seed));
        label(x+16,y+305,text,ivory);
        label(x+124,y+305,d.statsMessage.empty() ? "ARROWS BROWSE   /   REPLAY PAUSES AT 10 S"
                                                   : d.statsMessage,muted);
    }
    if (!d.fromCsv)
        button(450,d.cases().empty()?286:280,98,"SAVE CSV",false,!running && s.finished);
    label(x+16,y+325,"SOLVER INSPECTOR",mint);
    std::snprintf(text,sizeof(text),"I BATCH MAX %d",s.solverPeak.iterations);
    button(124,318,132,s.solverPeak.tick ? text : d.fromCsv ? "NO MAX IN CSV" : "I BATCH MAX -",
           false,s.solverPeak.tick>0);
    const int iterations = d.ready ? 0 : recording.solverPeak().iterations;
    std::snprintf(text,sizeof(text),"R RECORDING MAX %d",iterations);
    button(264,318,156,iterations ? text : "R RECORDING MAX -",false,iterations>0);
    std::snprintf(text,sizeof(text),"T TICK %d",trial.tick);
    button(428,318,120,text,false,trial.tick>0);
}

// Orient the close-up across the normal so the cone remains legible even
// for a contact viewed end-on by the tray camera.
void contactView(const Inspector& view, const Display& d) {
    const auto& call = view.solve();
    const auto& c = call.contacts[view.contact];
    const auto& sample = call.passes[view.pass].samples[view.contact];
    const auto& cube = view.config.cube;
    const int scale = uiScale(d);
    const int left = (d.width/scale-statsWidth)/2 + poseLeft;
    const int top = (d.height/scale-statsHeight)/2 + poseTop;
    glViewport(left*scale,d.height-(top+poseHeight)*scale,poseWidth*scale,poseHeight*scale);
    glEnable(GL_SCISSOR_TEST);
    glScissor(left*scale,d.height-(top+poseHeight)*scale,poseWidth*scale,poseHeight*scale);
    glClearColor(0.035f,0.07f,0.09f,1);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glEnable(GL_DEPTH_TEST);
    const Vec n = c.normal, p = c.point;
    const Vec u = glm::normalize(glm::cross(n,std::abs(n.y)<0.9 ? Vec(0,1,0) : Vec(1,0,0)));
    const Vec v = glm::cross(n,u);
    const double height = 1.55*cube.side, width = height*poseWidth/poseHeight;
    const auto camera = glm::lookAt(p+cube.side*(4.0*v+1.6*u+0.9*n),p,n);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(-width,width,-height,height,0,1);
    glMatrixMode(GL_MODELVIEW);
    glLoadMatrixd(glm::value_ptr(camera));
    if (c.b < 0) {
        color(0x20665f);
        quad(p-width*u-height*v,p+width*u-height*v,p+width*u+height*v,p-width*u+height*v);
    } else {
        dieMesh(call.poses[c.b],cube,colors[c.b]);
    }
    dieMesh(call.poses[c.a],cube,colors[c.a]);
    glDisable(GL_DEPTH_TEST);
    const double length = cube.side*1.25;
    const double radius = length*view.config.tray.friction;
    auto rim = [&](int i) {
        return p+length*n+radius*(std::cos(i*tau/32)*u+std::sin(i*tau/32)*v);
    };
    color(blue);
    glBegin(GL_LINE_LOOP);
    for (int i=0; i<32; ++i) vertex(rim(i));
    glEnd();
    glBegin(GL_LINES);
    for (int i=0; i<32; i+=4) { vertex(p); vertex(rim(i)); }
    glEnd();
    auto arrow = [&](Vec delta, unsigned tint) {
        const Vec tip = p+delta;
        const Vec wing = 0.055*glm::length(delta)*u;
        // Outline both arrows against light faces and matching die colors.
        for (bool outline : {true,false}) {
            glLineWidth(outline ? 4 : 2);
            color(outline ? 0x0b161c : tint);
            glBegin(GL_LINES);
            vertex(p); vertex(tip);
            vertex(tip); vertex(tip-0.12*delta+wing);
            vertex(tip); vertex(tip-0.12*delta-wing);
            glEnd();
        }
    };
    double peak = 0;
    for (const auto& pass : call.passes)
        peak = std::max(peak,pass.samples[view.contact].load);
    arrow(length*n,gold);
    if (peak > 0) arrow((sample.load*n+sample.shear)*(cube.side/peak),coral);
    glLineWidth(1);
    glPointSize(5);
    color(ivory);
    glBegin(GL_POINTS);
    vertex(p);
    glEnd();
    glDisable(GL_SCISSOR_TEST);
    glViewport(0,0,d.width,d.height);
}

void overlay(const Display& d, const Cube& cube, const Tray& tray,
             const Trial& trial, const Recording& recording) {
    const int scale = uiScale(d);
    const int w = d.width / scale, h = d.height / scale;
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(0, w, h, 0, -1, 1);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    glDisable(GL_DEPTH_TEST);
    glBegin(GL_QUADS);
    color(0x0b141a, 0.94);
    rect(0, 0, w, 34);
    rect(0, h-29, w, 29);
    color(mint);
    rect(14, 11, 2, 12);
    char line[128];
    std::snprintf(line, sizeof(line), "%dD6", d.count);
    label(22, 14, line, ivory);
    rateControl(d);
    std::snprintf(line, sizeof(line), "%.0f FPS %.0f UPS %.2f US/STEP",
                  d.fps, d.updatesPerSecond, d.microsPerStep);
    label(w - 15 - int(std::string_view(line).size()) * 6, 14, line, muted);

    bool tilted = false;
    for (int i = 0; i < d.count; ++i)
        tilted |= trial.face(i) < 0;
    const bool cutoff = d.replayingFailure && trial.tick == batchSeconds*d.hz;
    const char* status = d.ready ? "READY" : trial.total ? "SETTLED" : tilted ? "TILTED" : cutoff ? "TIMEOUT"
                           : d.paused ? "PAUSED" : trial.tick < recording.end() ? "REPLAY" : "ROLLING";
    label(158, 14, status, d.paused ? gold : ivory);
    if (d.slow) label(206, 14, "0.1X", gold);
    for (int i = 0; i < d.count; ++i) {
        const int x = diceX + i * 14;
        color(colors[i]);
        rect(x, 11, 11, 13);
        const char face = trial.face(i) < 0 ? 'X' : trial.face(i) ? char('0' + trial.face(i)) : '-';
        label(x + 3, 14, std::string_view(&face, 1), 0x101b22);
        if (d.telemetry && d.selected == i) {
            color(colors[i]);
            rect(x, 26, 11, 2);
        }
    }
    if (trial.total) {
        std::snprintf(line, sizeof(line), "SUM %d", trial.total);
        label(354, 14, line, gold);
    }
    label(14, h-18, "SPACE THROW", gold);
    if (d.ready) {
        label(93, h-18, "1-8 DICE  P PAUSE  S SLOW", ivory);
    } else {
        const int peak = recording.solverPeak().iterations;
        auto inspectButton = [&](int left, std::string_view text, bool enabled) {
            color(enabled ? 0x254942 : 0x1b2b31);
            rect(left,h-24,inspectWidth,19);
            label(left+inspectWidth/2-int(text.size())*3,h-18,text,enabled ? mint : muted);
        };
        inspectButton(inspectLeft,"I INSPECT",trial.tick > 0);
        std::snprintf(line,sizeof(line),"X MAX %d",peak);
        inspectButton(peakLeft,peak ? line : "X MAX -",peak > 0);
    }
    std::snprintf(line, sizeof(line), "SPEED %.1fX", d.launchSpeed);
    label(255, h-18, line, mint);
    const int length = w - speedMargin - speedStart;
    const int filled = int(std::round(length * (d.launchSpeed - 1) / speedRange));
    color(0x456168);
    rect(speedStart, h-16, length, 3);
    color(mint);
    rect(speedStart, h-16, filled, 3);
    color(ivory);
    rect(speedStart + filled - 3, h-21, 6, 13);
    color(d.stats.running() ? gold : 0x254942);
    rect(w-164, h-24, 59, 19);
    label(w-155, h-18, "M STATS", d.stats.running() ? 0x0b141a : mint);
    color(d.telemetry ? mint : 0x254942);
    rect(w-99, h-24, 87, 19);
    label(w-88, h-18, "T TELEMETRY", d.telemetry ? 0x0b141a : mint);
    if (d.telemetry)
        telemetry(d, w, h, cube, tray, trial, recording);
    timeline(d, w, h, trial, recording, cube, tray);
    if (d.panelOpen())
        statisticsPanel(d, w, h, cube, tray, trial, recording);
    glEnd();
    if (d.inspector && !d.inspector->trace.calls.empty())
        contactView(*d.inspector,d);
}
} // namespace

StatsAction statsClick(Display& d, double x, double y) {
    const int w = d.width / uiScale(d), h = d.height / uiScale(d);
    x *= w;
    y *= h;
    if (!d.panelOpen()) {
        if (y < h-24 || y >= h-5) return StatsAction::none;
        if (x >= w-164 && x < w-105) return StatsAction::toggle;
        if (!d.ready && x >= inspectLeft && x < inspectLeft+inspectWidth) return StatsAction::currentTick;
        if (!d.ready && x >= peakLeft && x < peakLeft+inspectWidth) return StatsAction::recordingMax;
        return StatsAction::none;
    }
    x -= (w-statsWidth)/2;
    y -= (h-statsHeight)/2;
    if (d.inspector) {
        auto& view = *d.inspector;
        if (x >= 476 && x < 548 && y >= 11 && y < 31) return StatsAction::back;
        if (view.trace.calls.empty()) return StatsAction::none;
        if (y >= 42 && y < 62) {
            if (x >= 16 && x < 36) return StatsAction::prevCall;
            if (x >= 144 && x < 164) return StatsAction::nextCall;
            if (x >= 180 && x < 200) return StatsAction::prevContact;
            if (x >= 336 && x < 356) return StatsAction::nextContact;
            if (x >= 372 && x < 392) return StatsAction::previous;
            if (x >= 528 && x < 548) return StatsAction::next;
        }
        if (x >= plotLeft && x < plotLeft+plotWidth && y >= plotTop && y < plotTop+plotHeight) {
            const int last = int(view.solve().passes.size()) - 1;
            view.pass = int(std::round(std::floor(x-plotLeft)*last/(plotWidth-1)));
        }
        if (view.checks && x >= 224 && x < 548 && y >= checkTop && y < checkTop + checkHeight*std::size(checks)) {
            const auto metric = checks[int(y-checkTop)/checkHeight].metric;
            const int worst = view.currentPass().worst(metric);
            if (view.currentPass().samples[worst].*metric > 0) view.contact = worst;
        }
        if (y >= 304 && y < 324) {
            if (x >= 280 && x < 348) return StatsAction::worstContact;
            if (x >= 354 && x < 430) return StatsAction::toggleChecks;
            if (x >= 436 && x < 548) return StatsAction::replay;
        }
        return StatsAction::none;
    }
    if (y >= 318 && y < 338) {
        if (x >= 124 && x < 256) return StatsAction::batchMax;
        if (x >= 264 && x < 420) return StatsAction::recordingMax;
        if (x >= 428 && x < 548) return StatsAction::currentTick;
    }
    if (x >= 476 && x < 548 && y >= 11 && y < 31)
        return StatsAction::toggle;
    if (y >= 42 && y < 62) {
        if (x >= 377 && x < 548)
            return d.stats.running() ? StatsAction::cancel : StatsAction::run;
        if (!d.stats.running())
            for (int i=0; i<int(sizes.size()); ++i)
                if (x >= 69+75*i && x < 139+75*i)
                    d.throws = sizes[i];
    }
    if (!d.cases().empty() && y >= 280 && y < 300) {
        if (x >= 16 && x < 74) return StatsAction::tilted;
        if (x >= 78 && x < 140) return StatsAction::timeouts;
        if (x >= 148 && x < 168) return StatsAction::previous;
        if (x >= 250 && x < 270) return StatsAction::next;
        if (x >= 332 && x < 442) return StatsAction::replay;
    }
    const int saveY = d.cases().empty() ? 286 : 280;
    if (!d.fromCsv && x >= 450 && x < 548 && y >= saveY && y < saveY+20)
        return StatsAction::save;
    return StatsAction::none;
}

int sumAt(const Display& d, double x, double y) {
    const int w = d.width / uiScale(d), h = d.height / uiScale(d);
    x = x*w - (w-statsWidth)/2 - sumLeft;
    y = y*h - (h-statsHeight)/2;
    if (x < 0 || x >= sumWidth || y < 174 || y >= sumBase)
        return 0;
    const int first = d.stats.config.count, bins = 5*first+1;
    return first + ((int(x)+1)*bins-1)/sumWidth;
}

bool contactButtonHit(const Display& d, double x, double y) {
    const int w = d.width / uiScale(d), h = d.height / uiScale(d);
    const int right = w - trackMargin;
    return x*w >= right-contactWidth && x*w < right && y*h >= h-footer+22 && y*h < h-footer+38;
}

std::optional<int> scrubTick(const Display& d, int end, double x, double y, bool captured) {
    const int w = d.width / uiScale(d), h = d.height / uiScale(d);
    const int width = w - trackStart - trackMargin;
    if (d.ready || width <= 0)
        return {};
    const double t = (x * w - trackStart) / width;
    if (!captured && (t < 0 || t > 1 || y*h < h-footer || y*h >= h-29))
        return {};
    return std::clamp(int(std::round(t * std::max(d.hz, end))), 0, end);
}

bool adjustLaunchSpeed(Display& d, double x, double y, bool captured) {
    const int w = d.width / uiScale(d), h = d.height / uiScale(d);
    const int length = w - speedMargin - speedStart;
    const double offset = x * w - speedStart;
    if (length <= 0 || (!captured && (offset < -6 || offset > length + 6 ||
                                      y * h < h - 26 || y * h > h - 3)))
        return false;
    const double fraction = std::clamp(offset / length, 0.0, 1.0);
    d.launchSpeed = 1.0 + std::round(fraction * speedRange * 10) / 10;
    return true;
}

void Display::adjustRate(bool increase) {
    if (increase) {
        const auto next = std::ranges::upper_bound(rates, nextHz);
        if (next != rates.end())
            nextHz = *next;
    } else {
        const auto current = std::ranges::lower_bound(rates, nextHz);
        if (current != rates.begin())
            nextHz = *(current - 1);
    }
    if (ready)
        hz = nextHz;
}

bool clickOverlay(Display& d, double x, double y) {
    const int w = d.width / uiScale(d), h = d.height / uiScale(d);
    x *= w;
    y *= h;
    if (d.telemetry && x >= w-74 && x < w-11 && y >= 46 && y < 64) {
        d.graphs = !d.graphs;
        return true;
    }
    if (x >= w-99 && x < w-12 && y >= h-24 && y < h-5) {
        d.telemetry = !d.telemetry;
        return true;
    }
    if (y >= 8 && y < 8 + buttonSize) {
        if (x >= minusX && x < minusX + buttonSize)
            d.adjustRate(false);
        if (x >= plusX && x < plusX + buttonSize)
            d.adjustRate(true);
    }
    if (y >= 8 && y < 28 && x >= diceX && x < diceX + d.count * 14) {
        d.selected = int(x - diceX) / 14;
        d.telemetry = true;
        return true;
    }
    if (y >= h-footer+6 && y < h-footer+22) {
        if (x >= w-122 && x < w-72) d.paths = !d.paths;
        if (x >= w-68 && x < w-10) d.follow = !d.follow;
    }
    return y < 34 || y >= h-footer || (d.telemetry && x >= w-panelWidth);
}

void render(const Cube& cube, const Tray& tray, std::span<const Pose> poses,
            const Camera& camera, const Display& d, const Trial& trial, const Recording& recording) {
    const int width = d.width - (d.telemetry ? panelWidth * uiScale(d) : 0);
    const int height = std::max(1, d.height - (34 + footer) * uiScale(d));
    glViewport(0, footer * uiScale(d), std::max(1, width), height);
    glClearColor(0.06f, 0.095f, 0.12f, 1);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    const double aspect = double(std::max(1, width)) / height;
    const double distance = std::max(0.427, 0.61 / aspect) / (camera.zoom * (d.follow ? 2.4 : 1.0));
    const double horizontal = std::cos(camera.elevation);
    const Vec eye = distance * Vec(horizontal * std::sin(camera.yaw),
                                   std::sin(camera.elevation),
                                   horizontal * std::cos(camera.yaw));
    auto projection = glm::perspective(glm::radians(41.0), aspect, 0.002, 5.0);
    projection[2][1] -= 0.07; // reserve room for the foreshortened near rail
    const Vec target = d.follow ? poses[d.selected].center : Vec(0);
    const auto view = glm::lookAt(eye + target, target, Vec(0,1,0));
    glMatrixMode(GL_PROJECTION);
    glLoadMatrixd(glm::value_ptr(projection));
    glMatrixMode(GL_MODELVIEW);
    glLoadMatrixd(glm::value_ptr(view));
    trayMesh(tray);
    for (const auto& pose : poses)
        shadow(pose, cube);
    for (std::size_t i = 0; i < poses.size(); ++i)
        dieMesh(poses[i], cube, colors[i]);
    if (!d.ready && d.paths) {
        glDepthMask(GL_FALSE);
        const auto samples = recording.frames();
        const int end = std::min(int(samples.size()), trial.tick / recording.spacing() + 1);
        for (int i = 0; i < d.count; ++i) {
            color(colors[i], i == d.selected ? 0.92 : 0.55);
            glBegin(GL_LINE_STRIP);
            for (int j = 0; j < end; ++j)
                vertex(samples[j].bodies[i].pose.center);
            vertex(poses[i].center);
            glEnd();
        }
        glDepthMask(GL_TRUE);
    }
    if (d.paused && trial.impact.impulse > 0) {
        const auto& hit = trial.impact;
        glDisable(GL_DEPTH_TEST);
        color(gold);
        glBegin(GL_LINES);
        vertex(hit.point);
        vertex(hit.point + hit.normal * cube.side);
        glEnd();
        glPointSize(7);
        glBegin(GL_POINTS);
        vertex(hit.point);
        glEnd();
    }
    glViewport(0, 0, d.width, d.height);
    overlay(d, cube, tray, trial, recording);
}

} // namespace dice
