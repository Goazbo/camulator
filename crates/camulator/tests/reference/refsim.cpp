// Reference stock simulator, used only by tests. Slow and simple on purpose.
//
// It was written without reading camulator's sources or interfaces, and it uses
// different methods, so that the two do not share mistakes:
//   - the stock is dexels (lists of solid intervals along grid columns), in the
//     X, Y and Z directions for rotary work and in Z alone for 3 axis work;
//   - the columns are offset from the stock's corner by an odd fraction of a
//     cell, so they do not sit on anyone's voxel centers;
//   - motion is replayed as very many poses (default every 0.02 mm of relative
//     travel), each interpolated exactly in the machine's own axes; there are
//     no segments and no fitted curves;
//   - each pose is cut exactly: column line against the convex tool solid.
//
// Assumptions:
//   - Input is the canonical output of LinuxCNC's rs274. All numbers in it are
//     program coordinates; lengths are in the units last set.
//   - Machine axes move linearly and together between the ends of a move
//     (arcs: linearly in angle, radius, the third axis and A). Feed rates and
//     the shape of a real controller's rapid are ignored; G0 is straight.
//   - The tool always points along machine +Z. X, Y, Z give its tip.
//   - The rotary axis is parallel to X. Stock is given in program coordinates
//     as it stands at A0.
//   - Sense "stock": +A turns the stock right handed about +X (at A90 the side
//     that was up faces -Y). Sense "tool" is the opposite.
//   - Cutters extend upward without end at their largest radius.
//   - Unless --start is given, the first move only positions the tool and is
//     not cut, because rs274 assumes a start at 0 0 0, which may be inside the
//     stock.
//   - After the comment (fuzz: machine moved), the next rapid only positions the
//     tool too: fuzz.py's machine standing elsewhere.
//   - rs274 prints 4 decimals, so inch programs are rounded to 0.0025 mm.
//
// Build: g++ -O2 -std=c++17 -pthread refsim.cpp -o refsim
//
//   refsim sim     JOB PROG.canon OUT.dex [--cell C] [--step S] [--start X Y Z A]
//                  [--three 1]   (dexels along X, Y and Z also without A moves)
//   refsim stl     JOB IN.stl OUT.dex [--cell C]      (Z dexels, top surface)
//   refsim compare A.dex B.dex [--tol T] [--near N]   (exit 0 pass, 1 fail)
//       A difference longer than T fails, but for the part within N (default T)
//       of a step between neighboring columns, in both results. N of a cell is
//       only for two simulators that work differently: any surface can then be
//       off by that much. With dexels in three directions, a wall that has
//       shifted shows in those that meet it square on.
//   refsim render  JOB IN.dex OUT.png
//
// JOB file, one item per line, # starts a comment:
//   stock box X0 Y0 Z0 X1 Y1 Z1
//   stock cylinder X0 X1 RADIUS [AXIS_Y AXIS_Z]
//   sense stock|tool
//   tool N flat DIAMETER
//   tool N ball DIAMETER
//   tool N v DIAMETER INCLUDED_ANGLE [TIP_DIAMETER]
//   tool N taper TIP_DIAMETER HALF_ANGLE DIAMETER     (tapered ball nose)
//   start_tool N

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

using std::string;
using std::vector;
static const double PI = 3.14159265358979323846;
static const double INF = 1e30;
static const double OFFSET = 0.637;  // column position within its cell

[[noreturn]] static void die(const string &m) {
    std::cerr << "refsim: " << m << "\n";
    std::exit(2);
}

// All of the text as a finite number.
static double number(const string &text, const string &where) {
    char *end = nullptr;
    double v = std::strtod(text.c_str(), &end);
    while (end && (*end == ' ' || *end == '\t' || *end == '\r')) end++;
    if (text.empty() || end == text.c_str() || *end || !std::isfinite(v))
        die("not a number: " + text + " in " + where);
    return v;
}

struct V3 {
    double v[3];
    double &operator[](int i) { return v[i]; }
    double operator[](int i) const { return v[i]; }
};
static V3 operator-(V3 a, V3 b) { return {{a[0] - b[0], a[1] - b[1], a[2] - b[2]}}; }
static V3 operator+(V3 a, V3 b) { return {{a[0] + b[0], a[1] + b[1], a[2] + b[2]}}; }
static V3 operator*(V3 a, double s) { return {{a[0] * s, a[1] * s, a[2] * s}}; }
static double dot(V3 a, V3 b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

// ---------------------------------------------------------------- job

struct Tool {
    double R = 0;                    // largest radius
    double sr = 0;                   // tip sphere radius, 0 if none
    bool cone = false;               // has a conical part
    double ha = 0, hb = 0, r0 = 0, k = 0;  // cone: radius r0 + k (h - ha)
    double cyl = 0;                  // the endless cylinder starts at this height
};

struct Job {
    bool cylinder = false, have_stock = false;
    V3 lo{}, hi{};                   // bounding box of the stock
    double cx0 = 0, cx1 = 0, crad = 0, ay = 0, az = 0;
    double sense = 1;
    int start_tool = -1;
    std::map<int, Tool> tools;
};

static Tool make_tool(const string &shape, std::istringstream &in) {
    Tool t;
    double d;
    if (shape == "flat") {
        in >> d;
        t.R = d / 2;
    } else if (shape == "ball") {
        in >> d;
        t.R = t.sr = d / 2;
        t.cyl = t.R;
    } else if (shape == "v") {
        double ang, tip = 0;
        in >> d >> ang;
        if (!in) die("bad v tool");
        if (!(in >> tip)) { tip = 0; in.clear(); }
        if (!(ang > 0 && ang < 180 && tip >= 0 && tip < d)) die("impossible v tool");
        t.R = d / 2;
        t.cone = true;
        t.r0 = tip / 2;
        t.k = std::tan(ang / 2 * PI / 180);
        t.hb = t.cyl = (t.R - t.r0) / t.k;
        return t;
    } else if (shape == "taper") {
        double tip, half;
        in >> tip >> half >> d;
        if (!in || !(half > 0 && half < 90 && tip > 0 && tip < d)) die("impossible taper tool");
        double a = half * PI / 180;
        t.R = d / 2;
        t.sr = tip / 2;
        t.cone = true;
        t.ha = t.sr * (1 - std::sin(a));  // cone tangent to the tip sphere
        t.r0 = t.sr * std::cos(a);
        t.k = std::tan(a);
        t.hb = t.cyl = t.ha + (t.R - t.r0) / t.k;
    } else {
        die("unknown tool shape " + shape);
    }
    if (!in || t.R <= 0) die("bad tool");
    return t;
}

static Job read_job(const string &path) {
    std::ifstream f(path);
    if (!f) die("cannot read " + path);
    Job j;
    string line;
    while (std::getline(f, line)) {
        line = line.substr(0, line.find('#'));
        std::istringstream in(line);
        string key;
        if (!(in >> key)) continue;
        if (key == "stock") {
            string kind;
            in >> kind;
            if (kind == "box") {
                in >> j.lo[0] >> j.lo[1] >> j.lo[2] >> j.hi[0] >> j.hi[1] >> j.hi[2];
                if (!in || !(j.lo[0] < j.hi[0] && j.lo[1] < j.hi[1] && j.lo[2] < j.hi[2]))
                    die("bad box");
            } else if (kind == "cylinder") {
                j.cylinder = true;
                in >> j.cx0 >> j.cx1 >> j.crad;
                if (!in || !(j.cx0 < j.cx1 && j.crad > 0)) die("bad cylinder");
                if (!(in >> j.ay >> j.az)) j.ay = j.az = 0;
                j.lo = {{j.cx0, j.ay - j.crad, j.az - j.crad}};
                j.hi = {{j.cx1, j.ay + j.crad, j.az + j.crad}};
            } else {
                die("unknown stock " + kind);
            }
            j.have_stock = true;
        } else if (key == "sense") {
            string s;
            in >> s;
            if (s != "stock" && s != "tool") die("sense must be stock or tool");
            j.sense = s == "stock" ? 1 : -1;
        } else if (key == "tool") {
            int n;
            string shape;
            in >> n >> shape;
            j.tools[n] = make_tool(shape, in);
        } else if (key == "start_tool") {
            if (!(in >> j.start_tool)) die("bad start_tool");
        } else {
            die("unknown job item " + key);
        }
    }
    if (!j.have_stock) die("job has no stock");
    return j;
}

// ---------------------------------------------------------------- dexels

struct Iv { double a, b; };
typedef vector<Iv> Col;

// Columns run along axis d; (u, v) are the other two axes, u < v.
struct Grid {
    int d = 2, u = 0, v = 1, nu = 0, nv = 0;
    double u0 = 0, v0 = 0, c = 0.25;
    vector<Col> col;
    double pu(int i) const { return u0 + (i + OFFSET) * c; }
    double pv(int j) const { return v0 + (j + OFFSET) * c; }
    Col &at(int i, int j) { return col[(size_t)j * nu + i]; }
    const Col &at(int i, int j) const { return col[(size_t)j * nu + i]; }
};

static Grid make_grid(const Job &job, int d, double c) {
    Grid g;
    g.d = d;
    g.u = d == 0 ? 1 : 0;
    g.v = d == 2 ? 1 : 2;
    g.c = c;
    g.u0 = job.lo[g.u];
    g.v0 = job.lo[g.v];
    g.nu = (int)std::ceil((job.hi[g.u] - g.u0) / c);
    g.nv = (int)std::ceil((job.hi[g.v] - g.v0) / c);
    if ((double)g.nu * g.nv > 5e7) die("grid too large; use a larger cell");
    g.col.resize((size_t)g.nu * g.nv);
    return g;
}

static void fill_stock(const Job &job, Grid &g) {
    for (int j = 0; j < g.nv; j++)
        for (int i = 0; i < g.nu; i++) {
            V3 p{};
            p[g.u] = g.pu(i);
            p[g.v] = g.pv(j);
            if (p[g.u] >= job.hi[g.u] || p[g.v] >= job.hi[g.v]) continue;
            double a = job.lo[g.d], b = job.hi[g.d];
            if (job.cylinder) {
                if (g.d == 0) {
                    double y = p[1] - job.ay, z = p[2] - job.az;
                    if (y * y + z * z > job.crad * job.crad) continue;
                } else {
                    int o = g.d == 1 ? 2 : 1;  // the other transverse axis
                    double mid_o = o == 1 ? job.ay : job.az;
                    double mid_d = g.d == 1 ? job.ay : job.az;
                    double s = job.crad * job.crad - (p[o] - mid_o) * (p[o] - mid_o);
                    if (s <= 0) continue;
                    a = mid_d - std::sqrt(s);
                    b = mid_d + std::sqrt(s);
                }
            }
            g.at(i, j).push_back({a, b});
        }
}

// Remove [lo, hi]; returns the length removed.
static double subtract(Col &col, double lo, double hi) {
    double removed = 0;
    for (size_t i = 0; i < col.size(); i++) {
        Iv s = col[i];
        double a = std::max(s.a, lo), b = std::min(s.b, hi);
        if (b <= a) continue;
        removed += b - a;
        bool left = a - s.a > 1e-7, right = s.b - b > 1e-7;
        if (left && right) {
            col[i].b = a;
            col.insert(col.begin() + i + 1, {b, s.b});
            i++;
        } else if (left) {
            col[i].b = a;
        } else if (right) {
            col[i].a = b;
        } else {
            col.erase(col.begin() + i);
            i--;
        }
    }
    return removed;
}

// ---------------------------------------------------------------- line / tool

struct Hull {
    double a = INF, b = -INF;
    void add(double lo, double hi) {
        if (hi >= lo) { a = std::min(a, lo); b = std::max(b, hi); }
    }
};

// Where is A t^2 + B t + C <= 0, within [s0, s1]?
static void quad(double A, double B, double C, double s0, double s1, Hull &out) {
    if (std::fabs(A) < 1e-12) {
        if (std::fabs(B) < 1e-12) {
            if (C <= 0) out.add(s0, s1);
        } else if (B > 0) {
            out.add(s0, std::min(s1, -C / B));
        } else {
            out.add(std::max(s0, -C / B), s1);
        }
        return;
    }
    double D = B * B - 4 * A * C;
    if (D <= 0) {
        if (A < 0) out.add(s0, s1);
        return;
    }
    double q = std::sqrt(D);
    double r1 = (-B - q) / (2 * A), r2 = (-B + q) / (2 * A);
    if (r1 > r2) std::swap(r1, r2);
    if (A > 0) {
        out.add(std::max(s0, r1), std::min(s1, r2));
    } else {
        out.add(s0, std::min(s1, r1));
        out.add(std::max(s0, r2), s1);
    }
}

// The t range where h0 + t du is in [ha, hb].
static bool slab(double h0, double du, double ha, double hb, double &s0, double &s1) {
    if (std::fabs(du) < 1e-12) {
        s0 = -INF;
        s1 = INF;
        return h0 >= ha && h0 <= hb;
    }
    double a = (ha - h0) / du, b = (hb - h0) / du;
    s0 = std::max(-INF, std::min(a, b));
    s1 = std::min(INF, std::max(a, b));
    return true;
}

// Line o + t e_d against the tool with tip at `tip` pointing along unit `u`.
// The solid is convex, so the result is one interval.
static Hull line_tool(const Tool &t, V3 tip, V3 u, V3 o, int d) {
    Hull out;
    V3 w = o - tip;
    double h0 = dot(w, u), du = u[d], wd = w[d], ww = dot(w, w);
    double A = 1 - du * du, B = 2 * (wd - h0 * du), C = ww - h0 * h0;
    double s0, s1;
    if (slab(h0, du, t.cyl, INF, s0, s1)) quad(A, B, C - t.R * t.R, s0, s1, out);
    if (t.cone && slab(h0, du, t.ha, t.hb, s0, s1)) {
        double m0 = t.r0 + t.k * (h0 - t.ha), m1 = t.k * du;
        quad(A - m1 * m1, B - 2 * m0 * m1, C - m0 * m0, s0, s1, out);
    }
    if (t.sr > 0) {
        V3 q = w - u * t.sr;
        quad(1, 2 * q[d], dot(q, q) - t.sr * t.sr, -INF, INF, out);
    }
    return out;
}

struct Stats { double rapid = 0; };

static void cut(const Job &job, Grid &g, const Tool &t, V3 tip, V3 u, bool rapid, Stats &st) {
    // highest point along the axis that can still touch the stock
    double hmax = -INF;
    for (int k = 0; k < 8; k++) {
        V3 p{{k & 1 ? job.hi[0] : job.lo[0], k & 2 ? job.hi[1] : job.lo[1],
              k & 4 ? job.hi[2] : job.lo[2]}};
        hmax = std::max(hmax, dot(p - tip, u));
    }
    if (hmax < 0) return;
    V3 end = tip + u * hmax, lo{}, hi{};
    for (int k = 0; k < 3; k++) {
        double e = t.R * std::sqrt(std::max(0.0, 1 - u[k] * u[k]));
        if (t.sr > 0) e = t.R;
        lo[k] = std::min(tip[k], end[k]) - e;
        hi[k] = std::max(tip[k], end[k]) + e;
        if (hi[k] < job.lo[k] || lo[k] > job.hi[k]) return;
    }
    auto index = [&](double x, double x0) { return (x - x0) / g.c - OFFSET; };
    int i0 = std::max(0, (int)std::ceil(index(lo[g.u], g.u0)));
    int i1 = std::min(g.nu - 1, (int)std::floor(index(hi[g.u], g.u0)));
    for (int i = i0; i <= i1; i++) {
        double vlo = lo[g.v], vhi = hi[g.v];
        // X columns: u lies in the YZ plane, so only a strip along it matters
        if (g.d == 0 && std::fabs(u[1]) > 0.05) {
            double dy = g.pu(i) - tip[1];
            double a = tip[2] + (dy * u[2] - t.R) / u[1];
            double b = tip[2] + (dy * u[2] + t.R) / u[1];
            vlo = std::max(vlo, std::min(a, b));
            vhi = std::min(vhi, std::max(a, b));
        }
        int j0 = std::max(0, (int)std::ceil(index(vlo, g.v0)));
        int j1 = std::min(g.nv - 1, (int)std::floor(index(vhi, g.v0)));
        for (int j = j0; j <= j1; j++) {
            Col &col = g.at(i, j);
            if (col.empty()) continue;
            V3 o{};
            o[g.u] = g.pu(i);
            o[g.v] = g.pv(j);
            Hull h = line_tool(t, tip, u, o, g.d);
            if (h.b <= h.a) continue;
            double r = subtract(col, h.a, h.b);
            if (rapid) st.rapid += r * g.c * g.c;
        }
    }
}

// ---------------------------------------------------------------- canon

struct Move {
    bool rapid = false, arc = false;
    V3 p0{}, p1{};
    double a0 = 0, a1 = 0;
    int tool = -1;
    // arc: plane axes (f, s), center, turns
    int f = 0, s = 1;
    double cf = 0, cs = 0, sweep = 0;
};

static vector<Move> read_canon(const string &path, const Job &job, bool have_start,
                               const double *start) {
    std::ifstream f(path);
    if (!f) die("cannot read " + path);
    vector<Move> moves;
    V3 pos{};
    double a = 0, unit = 1, printed = 1;  // the unit in which pos was printed
    int tool = job.start_tool, selected = job.start_tool, pf = 0, ps = 1;
    bool first = !have_start, ended = false;
    if (have_start) {
        pos = {{start[0], start[1], start[2]}};
        a = start[3];
    }
    string line;
    while (std::getline(f, line)) {
        size_t open = line.find('('), close = line.rfind(')');
        if (open == string::npos && line.find_first_not_of(" \t\r") == string::npos) continue;
        if (open == string::npos || close == string::npos) die("damaged line: " + line);
        std::istringstream head(line.substr(0, open));
        string word, name;
        while (head >> word) name = word;
        string args = line.substr(open + 1, close - open - 1);
        vector<double> n;
        auto numbers = [&](size_t least) {
            // tool offsets are in groups that have only spaces inside
            string spaced = args;
            std::replace(spaced.begin(), spaced.end(), ',', ' ');
            std::istringstream in(spaced);
            string item;
            while (in >> item) n.push_back(number(item, line));
            if (n.size() < least) die("too few numbers: " + line);
        };
        static const std::set<string> harmless = {
            "COMMENT", "MESSAGE", "DWELL", "FLOOD_ON", "FLOOD_OFF", "MIST_ON", "MIST_OFF",
            "ON_RESET", "PALLET_SHUTTLE", "SET_FEED_MODE", "SET_FEED_RATE", "SET_FEED_REFERENCE",
            "SET_MOTION_CONTROL_MODE", "SET_NAIVECAM_TOLERANCE", "SET_SPINDLE_MODE",
            "SET_SPINDLE_SPEED", "START_CHANGE", "START_SPINDLE_CLOCKWISE",
            "START_SPINDLE_COUNTERCLOCKWISE", "STOP_SPINDLE_TURNING", "PROGRAM_STOP",
            "OPTIONAL_PROGRAM_STOP", "ENABLE_FEED_OVERRIDE", "DISABLE_FEED_OVERRIDE",
            "ENABLE_SPEED_OVERRIDE", "DISABLE_SPEED_OVERRIDE"};
        if (name == "COMMENT" && args == "\"fuzz: machine moved\"") {
            first = true;
        } else if (name == "USE_LENGTH_UNITS") {
            if (args.find("INCHES") != string::npos) unit = 25.4;
            else if (args.find("MM") != string::npos) unit = 1;
            else die("unknown units " + args);
        } else if (name == "SELECT_PLANE") {
            if (args.find("XY") != string::npos) { pf = 0; ps = 1; }
            else if (args.find("XZ") != string::npos) { pf = 2; ps = 0; }
            else if (args.find("YZ") != string::npos) { pf = 1; ps = 2; }
            else die("unknown plane " + args);
        } else if (name == "SELECT_TOOL") {
            numbers(1);
            selected = (int)n[0];  // the T number
        } else if (name == "CHANGE_TOOL") {
            // its argument is a place in the tool table, not the T number
            tool = selected;
        } else if (name == "SET_G5X_OFFSET" || name == "SET_G92_OFFSET" ||
                   name == "USE_TOOL_LENGTH_OFFSET" || name == "SET_XY_ROTATION") {
            numbers(1);
            for (size_t i = name == "SET_G5X_OFFSET" ? 1 : 0; i < n.size(); i++)
                if (std::fabs(n[i]) > 1e-9) die("offsets are not supported: " + line);
        } else if (name == "PROGRAM_END") {
            ended = true;
        } else if (name == "STRAIGHT_TRAVERSE" || name == "STRAIGHT_FEED" || name == "ARC_FEED") {
            Move m;
            m.rapid = name == "STRAIGHT_TRAVERSE";
            m.arc = name == "ARC_FEED";
            m.p0 = pos;
            m.a0 = a;
            m.tool = tool;
            numbers(m.arc ? 7 : 4);
            for (size_t i = m.arc ? 7 : 4; i < n.size(); i++)
                if (n[i] != 0) die("only X Y Z A are supported: " + line);
            if (m.arc) {
                m.f = pf;
                m.s = ps;
                int third = 3 - pf - ps;
                m.p1 = pos;
                m.p1[pf] = n[0] * unit;
                m.p1[ps] = n[1] * unit;
                m.p1[third] = n[5] * unit;
                m.cf = n[2] * unit;
                m.cs = n[3] * unit;
                m.a1 = n[6];
                int turns = (int)n[4];
                if (turns == 0) die("arc with no rotation: " + line);
                double t0 = std::atan2(pos[ps] - m.cs, pos[pf] - m.cf);
                double t1 = std::atan2(m.p1[ps] - m.cs, m.p1[pf] - m.cf);
                double sw = t1 - t0;
                // The same place, printed with 4 decimals in either unit.
                bool full = std::hypot(m.p1[pf] - pos[pf], m.p1[ps] - pos[ps]) <
                            (unit == printed ? 1e-7 : 1e-4 * 25.4);
                if (turns > 0) {
                    while (sw <= 0) sw += 2 * PI;
                    while (sw > 2 * PI) sw -= 2 * PI;
                    if (full) sw = 2 * PI;
                } else {
                    while (sw >= 0) sw -= 2 * PI;
                    while (sw < -2 * PI) sw += 2 * PI;
                    if (full) sw = -2 * PI;
                }
                m.sweep = sw + (turns > 0 ? turns - 1 : turns + 1) * 2 * PI;
            } else {
                m.p1 = {{n[0] * unit, n[1] * unit, n[2] * unit}};
                m.a1 = n[3];
            }
            pos = m.p1;
            printed = unit;
            a = m.a1;
            if (first && !m.rapid) die("the first move is no rapid: say where it --start s");
            if (first) { first = false; continue; }
            moves.push_back(m);
        } else if (!harmless.count(name)) {
            die("unsupported: " + line);
        }
    }
    if (!ended) die("no PROGRAM_END: did rs274 fail?");
    return moves;
}

// ---------------------------------------------------------------- simulate

static void run_grid(const Job &job, Grid &g, const vector<Move> &moves, double step, Stats &st) {
    double reach = 0;  // farthest stock point from the rotary axis
    if (job.cylinder) {
        reach = job.crad;
    } else {
        for (double y : {job.lo[1], job.hi[1]})
            for (double z : {job.lo[2], job.hi[2]})
                reach = std::max(reach, std::hypot(y - job.ay, z - job.az));
    }
    for (const Move &m : moves) {
        auto it = job.tools.find(m.tool);
        if (it == job.tools.end()) die("job has no tool " + std::to_string(m.tool));
        const Tool &t = it->second;
        double len;
        double r0 = 0, r1 = 0, t0 = 0;
        if (m.arc) {
            r0 = std::hypot(m.p0[m.f] - m.cf, m.p0[m.s] - m.cs);
            r1 = std::hypot(m.p1[m.f] - m.cf, m.p1[m.s] - m.cs);
            t0 = std::atan2(m.p0[m.s] - m.cs, m.p0[m.f] - m.cf);
            int third = 3 - m.f - m.s;
            len = std::hypot(std::fabs(m.sweep) * std::max(r0, r1), m.p1[third] - m.p0[third]);
        } else {
            len = std::sqrt(dot(m.p1 - m.p0, m.p1 - m.p0));
        }
        len += std::fabs(m.a1 - m.a0) * PI / 180 * reach;
        long n = std::max(1L, (long)std::ceil(len / step));
        for (long i = 0; i <= n; i++) {
            double s = (double)i / n;
            V3 p = m.p0 + (m.p1 - m.p0) * s;
            if (m.arc) {
                double th = t0 + m.sweep * s, r = r0 + (r1 - r0) * s;
                p[m.f] = m.cf + r * std::cos(th);
                p[m.s] = m.cs + r * std::sin(th);
            }
            // into the stock's frame: turn back by the stock's rotation
            double ang = -job.sense * (m.a0 + (m.a1 - m.a0) * s) * PI / 180;
            double c = std::cos(ang), sn = std::sin(ang);
            double y = p[1] - job.ay, z = p[2] - job.az;
            V3 tip{{p[0], job.ay + y * c - z * sn, job.az + y * sn + z * c}};
            V3 u{{0, -sn, c}};
            cut(job, g, t, tip, u, m.rapid, st);
        }
    }
}

// ---------------------------------------------------------------- files

struct Dex { vector<Grid> grids; };

static void write_dex(const string &path, const Dex &x) {
    std::ofstream f(path, std::ios::binary);
    if (!f) die("cannot write " + path);
    f.precision(17);
    f << "REFDEXEL1 " << x.grids.size() << "\n";
    for (const Grid &g : x.grids) {
        f << g.d << " " << g.nu << " " << g.nv << " " << g.u0 << " " << g.v0 << " " << g.c << "\n";
        for (const Col &col : g.col) {
            uint32_t n = col.size();
            f.write((const char *)&n, 4);
            for (Iv s : col) {
                float v[2] = {(float)s.a, (float)s.b};
                f.write((const char *)v, 8);
            }
        }
    }
    f.close();
    if (!f) die("cannot write all of " + path);
}

static Dex read_dex(const string &path) {
    std::ifstream f(path, std::ios::binary);
    if (!f) die("cannot read " + path);
    string magic;
    size_t ng = 0;
    f >> magic >> ng;
    if (magic != "REFDEXEL1" || ng < 1 || ng > 3) die(path + " is not a dexel file");
    Dex x;
    for (size_t k = 0; k < ng; k++) {
        Grid g;
        f >> g.d >> g.nu >> g.nv >> g.u0 >> g.v0 >> g.c;
        f.get();
        if (!f || g.nu < 1 || g.nv < 1 || (double)g.nu * g.nv > 5e7) die("bad grid in " + path);
        g.u = g.d == 0 ? 1 : 0;
        g.v = g.d == 2 ? 1 : 2;
        g.col.resize((size_t)g.nu * g.nv);
        for (Col &col : g.col) {
            uint32_t n = 0;
            f.read((char *)&n, 4);
            if (!f || n > 100000) die("bad column in " + path);
            for (uint32_t i = 0; i < n; i++) {
                float v[2];
                f.read((char *)v, 8);
                col.push_back({v[0], v[1]});
            }
        }
        if (!f) die("truncated " + path);
        x.grids.push_back(std::move(g));
    }
    return x;
}

// ---------------------------------------------------------------- sim / stl

static double opt(int argc, char **argv, const char *name, double def) {
    for (int i = 1; i + 1 < argc; i++)
        if (!std::strcmp(argv[i], name)) return number(argv[i + 1], name);
    return def;
}

// Everything from argv[from] on is one of these options and its values.
static void check_options(int argc, char **argv, int from, const std::map<string, int> &values) {
    for (int i = from; i < argc;) {
        auto it = values.find(argv[i]);
        if (it == values.end()) die(string("unknown option ") + argv[i]);
        if (i + it->second >= argc) die(string(argv[i]) + " needs a value");
        i += 1 + it->second;
    }
}

static int cmd_sim(int argc, char **argv) {
    check_options(argc, argv, 5, {{"--cell", 1}, {"--step", 1}, {"--three", 1}, {"--start", 4}});
    Job job = read_job(argv[2]);
    double c = opt(argc, argv, "--cell", 0.25), step = opt(argc, argv, "--step", 0.02);
    if (c <= 0 || step <= 0) die("cell and step must be positive");
    double start[4] = {0, 0, 0, 0};
    bool have_start = false;
    for (int i = 5; i + 4 < argc; i++)
        if (!std::strcmp(argv[i], "--start")) {
            for (int k = 0; k < 4; k++) start[k] = number(argv[i + 1 + k], "--start");
            have_start = true;
        }
    vector<Move> moves = read_canon(argv[3], job, have_start, start);
    bool rotary = job.cylinder || opt(argc, argv, "--three", 0) != 0;
    for (const Move &m : moves)
        if (m.a0 != 0 || m.a1 != 0) rotary = true;
    Dex x;
    for (int d : rotary ? vector<int>{0, 1, 2} : vector<int>{2}) {
        x.grids.push_back(make_grid(job, d, c));
        fill_stock(job, x.grids.back());
    }
    size_t n = x.grids.size();
    vector<std::array<double, 4>> before(n), after(n);
    auto moments = [](const Grid &g) {
        std::array<double, 4> m{};
        for (int j = 0; j < g.nv; j++)
            for (int i = 0; i < g.nu; i++)
                for (Iv s : g.at(i, j)) {
                    double vol = (s.b - s.a) * g.c * g.c;
                    double p[3];
                    p[g.u] = g.pu(i);
                    p[g.v] = g.pv(j);
                    p[g.d] = (s.a + s.b) / 2;
                    m[0] += vol;
                    for (int k = 0; k < 3; k++) m[k + 1] += vol * p[k];
                }
        return m;
    };
    for (size_t k = 0; k < n; k++) before[k] = moments(x.grids[k]);
    vector<Stats> st(n);
    vector<std::thread> threads;
    for (size_t k = 0; k < n; k++)
        threads.emplace_back([&, k] { run_grid(job, x.grids[k], moves, step, st[k]); });
    for (auto &t : threads) t.join();
    for (size_t k = 0; k < n; k++) {
        after[k] = moments(x.grids[k]);
        double vol = before[k][0] - after[k][0];
        std::printf("dexels %c: removed %.3f mm3 (by rapids %.3f)", "XYZ"[x.grids[k].d], vol,
                    st[k].rapid);
        if (vol > 1e-6) {
            std::printf(" centroid");
            for (int a = 1; a < 4; a++) std::printf(" %.3f", (before[k][a] - after[k][a]) / vol);
        }
        std::printf("\n");
    }
    write_dex(argv[4], x);
    return 0;
}

// Top surface of a binary STL as Z dexels from the stock's floor.
static int cmd_stl(int argc, char **argv) {
    check_options(argc, argv, 5, {{"--cell", 1}});
    Job job = read_job(argv[2]);
    if (job.cylinder) die("stl input is for box stock");
    Grid g = make_grid(job, 2, opt(argc, argv, "--cell", 0.25));
    std::ifstream f(argv[3], std::ios::binary);
    char head[80];
    uint32_t n = 0;
    f.read(head, 80);
    f.read((char *)&n, 4);
    if (!f) die("cannot read stl");
    vector<double> top(g.col.size(), -INF);
    for (uint32_t t = 0; t < n; t++) {
        char rec[50];
        f.read(rec, 50);
        if (!f) die("truncated stl");
        float q[12];
        std::memcpy(q, rec, 48);
        double ax = q[3], ay = q[4], az = q[5], bx = q[6], by = q[7], bz = q[8], cx = q[9],
               cy = q[10], cz = q[11];
        double den = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy);
        if (!(std::fabs(den) > 1e-12)) continue;
        auto lo = [&](double v, double v0) {
            return std::max(0, (int)std::ceil((v - v0) / g.c - OFFSET - 1e-9));
        };
        auto hi = [&](double v, double v0, int m) {
            return std::min(m - 1, (int)std::floor((v - v0) / g.c - OFFSET + 1e-9));
        };
        for (int j = lo(std::min({ay, by, cy}), g.v0); j <= hi(std::max({ay, by, cy}), g.v0, g.nv); j++)
            for (int i = lo(std::min({ax, bx, cx}), g.u0); i <= hi(std::max({ax, bx, cx}), g.u0, g.nu); i++) {
                double x = g.pu(i), y = g.pv(j);
                double l1 = ((by - cy) * (x - cx) + (cx - bx) * (y - cy)) / den;
                double l2 = ((cy - ay) * (x - cx) + (ax - cx) * (y - cy)) / den;
                double l3 = 1 - l1 - l2;
                if (l1 < -1e-7 || l2 < -1e-7 || l3 < -1e-7) continue;
                double &z = top[(size_t)j * g.nu + i];
                z = std::max(z, l1 * az + l2 * bz + l3 * cz);
            }
    }
    // a column with nothing above the floor has been cut through
    for (size_t k = 0; k < top.size(); k++)
        if (top[k] > job.lo[2] + 0.005) g.col[k].push_back({job.lo[2], std::min(top[k], job.hi[2])});
    Dex x;
    x.grids.push_back(std::move(g));
    write_dex(argv[4], x);
    return 0;
}

// ---------------------------------------------------------------- compare

static Col unite(Col a, const Col &b) {
    a.insert(a.end(), b.begin(), b.end());
    std::sort(a.begin(), a.end(), [](Iv x, Iv y) { return x.a < y.a; });
    Col out;
    for (Iv s : a)
        if (!out.empty() && s.a <= out.back().b) out.back().b = std::max(out.back().b, s.b);
        else out.push_back(s);
    return out;
}
static Col minus(Col a, const Col &b) {
    for (Iv s : b) subtract(a, s.a, s.b);
    return a;
}
static Col intersect(const Col &a, const Col &b) { return minus(a, minus(a, b)); }
static double longest(const Col &c) {
    double m = 0;
    for (Iv s : c) m = std::max(m, s.b - s.a);
    return m;
}

// The heights, in one column, that are within `near` of a surface of its own or
// of a step to a neighboring column.
static Col near_surface(const Grid &g, int i, int j, double near) {
    Col any = g.at(i, j), all = g.at(i, j);
    for (int dj = -1; dj <= 1; dj++)
        for (int di = -1; di <= 1; di++) {
            int x = i + di, y = j + dj;
            if (x < 0 || y < 0 || x >= g.nu || y >= g.nv) {
                all.clear();  // the side of the stock is a surface as well
                continue;
            }
            any = unite(any, g.at(x, y));
            all = intersect(all, g.at(x, y));
        }
    Col mixed = minus(any, all);
    // every end of the column's own intervals is a surface too
    for (Iv s : g.at(i, j)) {
        mixed.push_back({s.a, s.a});
        mixed.push_back({s.b, s.b});
    }
    for (Iv &s : mixed) { s.a -= near; s.b += near; }
    return unite(mixed, {});
}

static int cmd_compare(int argc, char **argv) {
    check_options(argc, argv, 4, {{"--tol", 1}, {"--near", 1}});
    Dex a = read_dex(argv[2]), b = read_dex(argv[3]);
    double tol = opt(argc, argv, "--tol", 0.01), near = opt(argc, argv, "--near", tol);
    if (a.grids.size() != b.grids.size()) die("results are not the same kind");
    bool pass = true;
    for (size_t k = 0; k < a.grids.size(); k++) {
        const Grid &g = a.grids[k], &h = b.grids[k];
        if (g.d != h.d || g.nu != h.nu || g.nv != h.nv || std::fabs(g.u0 - h.u0) > 1e-9 ||
            std::fabs(g.v0 - h.v0) > 1e-9 || std::fabs(g.c - h.c) > 1e-12)
            die("grids differ");
        long differ = 0, over = 0, far = 0, used = 0;
        double worst = 0, worst_far = 0, fu = 0, fv = 0, fz = 0;
        for (int j = 0; j < g.nv; j++)
            for (int i = 0; i < g.nu; i++) {
                const Col &p = g.at(i, j), &q = h.at(i, j);
                if (!p.empty() || !q.empty()) used++;
                Col diff = unite(minus(p, q), minus(q, p));
                double m = longest(diff);
                if (m <= 1e-4) continue;  // float rounding
                differ++;
                worst = std::max(worst, m);
                if (m <= tol) continue;
                over++;
                // excused only if both results have a surface close by
                Col ok = intersect(near_surface(g, i, j, near), near_surface(h, i, j, near));
                Col rest = minus(diff, ok);
                double r = longest(rest);
                if (r <= tol) continue;
                far++;
                if (r > worst_far) {
                    worst_far = r;
                    fu = g.pu(i);
                    fv = g.pv(j);
                    for (Iv s : rest)
                        if (s.b - s.a == r) fz = (s.a + s.b) / 2;
                }
            }
        std::printf("dexels %c: %ld of %ld columns differ, largest %.4f mm; "
                    "%ld by more than %g; %ld of those away from any step, largest %.4f mm",
                    "XYZ"[g.d], differ, used, worst, over, tol, far, worst_far);
        if (far) {
            double p[3];
            p[g.u] = fu;
            p[g.v] = fv;
            p[g.d] = fz;
            std::printf(" at %.3f %.3f %.3f", p[0], p[1], p[2]);
            pass = false;
        }
        std::printf("\n");
    }
    std::printf("%s\n", pass ? "PASS" : "FAIL");
    return pass ? 0 : 1;
}

// ---------------------------------------------------------------- render

static void write_png(const string &path, int w, int h, const vector<uint8_t> &px) {
    auto be = [](string &s, uint32_t v) {
        for (int i = 24; i >= 0; i -= 8) s += (char)((v >> i) & 255);
    };
    auto crc = [](const string &s) {
        uint32_t c = 0xffffffffu;
        for (unsigned char ch : s) {
            c ^= ch;
            for (int i = 0; i < 8; i++) c = (c >> 1) ^ (0xedb88320u & (0u - (c & 1)));
        }
        return c ^ 0xffffffffu;
    };
    string raw;
    for (int y = 0; y < h; y++) {
        raw += '\0';
        raw.append((const char *)&px[(size_t)y * w], w);
    }
    string z = "\x78\x01";
    for (size_t at = 0; at < raw.size(); at += 65535) {
        uint16_t n = std::min<size_t>(65535, raw.size() - at), m = ~n;
        z += (char)(at + n == raw.size());
        z += (char)(n & 255);
        z += (char)(n >> 8);
        z += (char)(m & 255);
        z += (char)(m >> 8);
        z += raw.substr(at, n);
    }
    uint32_t s1 = 1, s2 = 0;
    for (unsigned char ch : raw) {
        s1 = (s1 + ch) % 65521;
        s2 = (s2 + s1) % 65521;
    }
    be(z, (s2 << 16) | s1);
    string out = "\x89PNG\r\n\x1a\n";
    auto chunk = [&](const string &type, const string &data) {
        be(out, data.size());
        string body = type + data;
        out += body;
        be(out, crc(body));
    };
    string hdr;
    be(hdr, w);
    be(hdr, h);
    hdr += string("\x08\x00\x00\x00\x00", 5);
    chunk("IHDR", hdr);
    chunk("IDAT", z);
    chunk("IEND", "");
    std::ofstream f(path, std::ios::binary);
    f << out;
}

static bool solid(const Grid &g, V3 p) {
    int i = (int)std::floor((p[g.u] - g.u0) / g.c - OFFSET + 0.5);
    int j = (int)std::floor((p[g.v] - g.v0) / g.c - OFFSET + 0.5);
    if (i < 0 || j < 0 || i >= g.nu || j >= g.nv) return false;
    for (Iv s : g.at(i, j))
        if (p[g.d] >= s.a && p[g.d] <= s.b) return true;
    return false;
}

// Box stock with Z dexels: height map from above. Otherwise: the cylinder
// unrolled, X to the right, angle downwards (0 at +Z, 90 at +Y), grey by the
// outermost radius of material, black where none is left. White is uncut.
static int cmd_render(int, char **argv) {
    Job job = read_job(argv[2]);
    Dex x = read_dex(argv[3]);
    int w, h;
    vector<uint8_t> px;
    auto shade = [](double f) { return (uint8_t)(20 + 180 * std::max(0.0, std::min(1.0, f))); };
    if (x.grids.size() == 1) {
        const Grid &g = x.grids[0];
        int m = std::max(1, 900 / std::max(g.nu, g.nv));
        w = g.nu * m;
        h = g.nv * m;
        px.assign((size_t)w * h, 0);
        for (int y = 0; y < h; y++)
            for (int i = 0; i < w; i++) {
                const Col &c = g.at(i / m, g.nv - 1 - y / m);
                if (c.empty()) continue;
                double z = c.back().b;
                px[(size_t)y * w + i] = z > job.hi[2] - 0.005
                                            ? 240
                                            : shade((z - job.lo[2]) / (job.hi[2] - job.lo[2]));
            }
    } else {
        double R = job.cylinder ? job.crad : std::max(job.hi[1] - job.ay, job.hi[2] - job.az);
        w = 900;
        h = 540;
        px.assign((size_t)w * h, 0);
        for (int y = 0; y < h; y++) {
            double th = (y + 0.5) / h * 2 * PI;
            double sy = std::sin(th), cz = std::cos(th);
            const Grid &g = x.grids[std::fabs(cz) >= std::fabs(sy) ? 2 : 1];
            for (int i = 0; i < w; i++) {
                double X = job.lo[0] + (i + 0.5) / w * (job.hi[0] - job.lo[0]);
                for (double r = R - 0.02; r > 0; r -= 0.02)
                    if (solid(g, {{X, job.ay + r * sy, job.az + r * cz}})) {
                        px[(size_t)y * w + i] = r > R - 0.2 ? 240 : shade(r / R);
                        break;
                    }
            }
        }
    }
    write_png(argv[4], w, h, px);
    return 0;
}

int main(int argc, char **argv) {
    string cmd = argc > 1 ? argv[1] : "";
    if (cmd == "sim" && argc >= 5) return cmd_sim(argc, argv);
    if (cmd == "stl" && argc >= 5) return cmd_stl(argc, argv);
    if (cmd == "compare" && argc >= 4) return cmd_compare(argc, argv);
    if (cmd == "render" && argc >= 5) return cmd_render(argc, argv);
    die("usage: refsim sim|stl|compare|render ... (see the header of refsim.cpp)");
}
