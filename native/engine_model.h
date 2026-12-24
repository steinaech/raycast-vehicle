// =============================================================================
//  ENGINE MODEL  -  engine sound simulated from pressure, valves, pipes and fire
//  SPDX-License-Identifier: MIT
// =============================================================================
//
//  Adapted from FIRING ORDER by Meenic, Copyright (c) 2026 Meenic, MIT License:
//  https://github.com/Meenic/firing-order   (version 1.1.1, commit eb07594)
//  The licence text is in LICENSE-firing-order.txt beside this file.
//
//  The gas, combustion, pipe, valve train, turbo and microphone code is Meenic's and is
//  kept close to the original on purpose, terse names included, so that later versions
//  can be compared and merged.
//
//  Changed for Raycast Vehicle:
//    * the original drives a car of its own; here a RaycastVehicle does, and the crank
//      follows its rpm (follow, gearbox, followVehicle, stepCrank)
//    * cranking, idling and stalling still run free on the simulated gas torque
//    * no clutch, gearbox, car, tyre or wind simulation, terminal, WAV or audio output
//    * the engines are EngineSoundSettings resources instead of a list in the code
//    * Voice, at the end, is new
// =============================================================================

#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <vector>

namespace engine_sound {

// =============================================================================
//  1. CONSTANTS AND SMALL HELPERS
// =============================================================================

constexpr double PI   = 3.14159265358979323846;
constexpr int    RATE = 48000;            // output sample rate
constexpr double SR   = RATE * 2.0;       // simulation rate (2x oversampled)
constexpr double DT   = 1.0 / SR;

constexpr double PATM = 101325.0;         // Pa
constexpr double RGAS = 287.0;            // J/(kg K)
constexpr double GAM  = 1.33;             // heat capacity ratio (hot-gas average)

static double clampd(double x, double lo, double hi) { return x < lo ? lo : (x > hi ? hi : x); }
static double smooth01(double x) { x = clampd(x, 0, 1); return x * x * (3 - 2 * x); }
static double lpCoef(double fc, double sr = SR) { return 1.0 - std::exp(-2 * PI * fc / sr); }

struct Rng {
    uint32_t s = 0x9E3779B9u;
    uint32_t next() { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return s; }
    double uni()   { return next() * (1.0 / 4294967296.0); }       // 0..1
    double bi()    { return uni() * 2.0 - 1.0; }                    // -1..1
    double gauss() { return (uni() + uni() + uni() + uni() - 2.0) * 1.732; }
};

struct OnePole {                                                    // 6 dB/oct low-pass
    double a = 1, z = 0;
    void   set(double fc, double sr = SR) { a = lpCoef(fc, sr); }
    double lp(double x) { z += a * (x - z); return z; }
    double hp(double x) { z += a * (x - z); return x - z; }
};

struct Biquad {
    double b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0, z1 = 0, z2 = 0;
    void bandpass(double f, double q, double sr) {
        double w = 2 * PI * f / sr, al = std::sin(w) / (2 * q), a0 = 1 + al;
        b0 = al / a0; b1 = 0; b2 = -b0; a1 = -2 * std::cos(w) / a0; a2 = (1 - al) / a0;
    }
    void lowpass(double f, double q, double sr) {
        double w = 2 * PI * f / sr, al = std::sin(w) / (2 * q), a0 = 1 + al, c = std::cos(w);
        b1 = (1 - c) / a0; b0 = b2 = b1 / 2; a1 = -2 * c / a0; a2 = (1 - al) / a0;
    }
    double run(double x) {
        double y = b0 * x + z1;
        z1 = b1 * x - a1 * y + z2;
        z2 = b2 * x - a2 * y;
        return y;
    }
};

struct Delay {
    std::vector<float> buf;
    size_t mask = 0, w = 0;
    void init(double maxSamples) {
        size_t n = 16;
        while (n < static_cast<size_t>(maxSamples) + 8) n <<= 1;
        buf.assign(n, 0.0f); mask = n - 1; w = 0;
    }
    void write(double x) { buf[w & mask] = static_cast<float>(x); ++w; }
    double read(double d) const {                                   // d >= 1
        size_t i = static_cast<size_t>(d);
        double f = d - static_cast<double>(i);
        return buf[(w - i) & mask] * (1 - f) + buf[(w - i - 1) & mask] * f;
    }
};

// =============================================================================
//  2. PIPES: one-dimensional pressure waves running in both directions
// =============================================================================

struct Pipe {
    Delay fwd, bwd;                 // fwd runs away from the engine, bwd runs back
    OnePole lossF, lossB;           // wall friction eats the high frequencies
    double D = 10;                  // travel time in samples
    double S = 1e-3, Z = 1, Y = 1;  // area, impedance, admittance
    double g = 1;                   // broadband loss
    double steep = 0, shF = 0;      // wave steepening (loud peaks travel faster)
    double outF = 0, outB = 0;      // what arrives at the far end / the engine end

    void init(double len, double area, double c, double rho, double lossHz, double gain, double steepness) {
        S = area; Z = rho * c / S; Y = 1 / Z;
        D = std::max(3.0, len / c * SR);
        fwd.init(D * 1.5 + 8); bwd.init(D * 1.5 + 8);
        lossF.set(lossHz); lossB.set(lossHz);
        g = gain; steep = steepness;
    }
    void arrive(double speed) {     // speed: relative speed of sound (hot gas is faster)
        double d = D / speed;
        // Finite-amplitude waves: crests catch up with troughs and form shock fronts.
        double k = clampd(outF * 8.9e-6 * steep, -0.14, 0.14);
        shF += 0.25 * (k - shF);
        outF = lossF.lp(fwd.read(std::max(1.0, d * (1 - shF)))) * g;
        outB = lossB.lp(bwd.read(std::max(1.0, d))) * g;
    }
    void send(double inF, double inB) { fwd.write(inF); bwd.write(inB); }
};

// Gas flow through a valve between a volume (cylinder) and the end of a pipe.
// Solved implicitly, so it stays stable no matter how far the valve is open.
// Returns mass flow out of the volume in kg/s; Upipe is the flow entering the pipe.
static inline double valveFlow(double Pc, double Tc, double V, double Pp, double Tp,
                               double Z, double A, double& Upipe) {
    if (Pp < 0.1 * PATM) Pp = 0.1 * PATM;
    const double d    = Pc - Pp;
    const bool   out  = d >= 0;
    const double Pu   = out ? Pc : Pp, Pd = out ? Pp : Pc, Tu = out ? Tc : Tp;
    const double rho  = Pu / (RGAS * Tu);
    // Volume change on the way through: the gas expands, and takes on the pipe's temperature.
    const double rat  = std::min(6.0, Pu / Pd) * (out ? Tp / Tc : 1.0);
    const double comp = GAM * Pc * DT / V;
    const double Zt   = out ? Z * rat + comp : Z + comp * rat;
    const double k    = 2 * A * A / rho;
    double U = 0.5 * (-k * Zt + std::sqrt(k * k * Zt * Zt + 4 * k * std::fabs(d)));
    U = std::min(U, 0.67 * A * std::sqrt(RGAS * Tu));               // choked at sonic speed
    if (!out) {                                                     // density at the actual port pressure
        Upipe = -U;
        return -U * std::max(0.1 * PATM, Pp - Z * U) / (RGAS * Tp);
    }
    Upipe = U * rat;
    return U * rho;
}

// =============================================================================
//  3. ENGINE DESCRIPTION
// =============================================================================

enum class Kind  { FourStroke, TwoStroke, Rotary };
enum class Blown { None, Turbo, Roots };
enum class Valve { None, BlowOff, Flutter };

struct CylSpec  { double fireDeg; int bank; double headerLen; int header; }; // header -1 = its own
struct PipeSpec { double len, dia, lossHz, gain; };                          // metres, metres, Hz, 0..1

struct EngineSpec {
    Kind   kind = Kind::FourStroke;
    bool   diesel = false;
    bool   pumpInjector = false;                 // the camshaft drives the injectors, so they knock
    std::vector<CylSpec> cyl;

    double litres = 2, boreStroke = 1.0, compression = 10.5, rodRatio = 1.7;
    double idle = 850, redline = 6500, inertia = 0.12;
    double breath = 1.0;                         // valve area multiplier
    double evo = 128, evc = 374, ivo = 346, ivc = 588;   // valve timing, deg after firing TDC
    double friction = 1.0;
    double burnVar = 0.03;                       // how much each combustion differs
    double burnDur = 52;
    bool   flap = false;                         // the sound comes from a loose flap, see flapSound()

    double headerDia = 0.042;
    std::vector<PipeSpec> exhaust;               // per bank, collector to tip
    int    crossAfter = -1;                      // X-pipe after this exhaust section
    double crossMix = 0;
    double steep = 1.0;                          // exhaust rasp
    double exNoise = 1.0;                        // turbulence hiss
    double airHz = 11000;                        // distance to the listener dulls the exhaust

    double runnerLen = 0.32, plenum = 3.0;       // metres, litres
    double ductLen = 0.45;

    Blown  blown = Blown::None;
    double boostBar = 0, spool = 1.0, whistle = 1.0;
    Valve  bov = Valve::None;

    bool   plain = false;                        // the plain mix: steady hiss and wind, no extra knock or variation
    double bare = 0;                             // 1 = open headers: full gas lets all the hiss and wind through
    double crackle = 0.0;                        // pops on the overrun, 0..1
    double exLevel = 1, inLevel = 0.35, mechLevel = 0.18, gearWhine = 0;
    std::array<double, 3> block{{850, 1900, 3600}};      // structure resonances, Hz

    double shiftTime = 0.22;                     // under 0.1 s = quick-shift, 0 = an automatic that never lifts
    double pedalTime = 0.20;                     // seconds for the foot to push the gas right down
    bool   propeller = false;                    // propeller load instead of a car
    double propGear = 1.0; int propBlades = 3; double propLevel = 0.5;
};

// What the vehicle tells its engine sound.
struct VehicleState {
    bool   running = false;
    double rpm = 0, throttle = 0;                // throttle 0..1
    int    gear = 1;                             // below 0 = reverse
    double roadSpeed = 0;                        // m/s
    double topGearShare = 1;                     // top gear ratio over this gear's ratio
};

// =============================================================================
//  4. THE ENGINE SIMULATION
// =============================================================================

class Engine {
public:
    EngineSpec spec;

    explicit Engine(const EngineSpec& s, bool calibrate = true) : spec(s) {
        build();
        if (calibrate) calibrateLevels();
    }

    // ---- controls ------------------------------------------------------------
    // What the vehicle does now. Call it before each block of steps.
    void follow(const VehicleState& state) {
        gasTarget = clampd(state.throttle, 0, 1);
        vel = std::max(0.0, state.roadSpeed);
        topGearShare = state.topGearShare;
        targetOmega = std::max(0.0, state.rpm) * 2 * PI / 60;
        if (state.running != ignition) { if (state.running) start(); else ignition = false; }
        if (state.gear != gear) beginShift(state.gear);
    }
    // Already running when first heard.
    void warmStart(const VehicleState& state) {
        ignition = true; catchT = starter = 0; gear = state.gear;
        omega = aim = lead = std::max(spec.idle, state.rpm) * 2 * PI / 60;
    }
    // Switched off before it was first heard.
    void standStill() { ignition = false; omega = 0; }
    double rpm() const { return omega * 60 / (2 * PI); }
    // Switched off and stood still: there is nothing to hear.
    bool isStill() const { return !ignition && omega < 0.5; }

    bool   inCabin = false;      // set by the microphone: inside a car the hiss stays steady at any load

    // One simulation step. Fills the exhaust (stereo), intake and mechanical signals.
    void step(double& exL, double& exR, double& in, double& mech) {
        pedals();
        gearbox();
        controls();
        const double dTheta = omega * DT;                               // crank radians this step
        thetaDeg += dTheta * (180 / PI);
        if (thetaDeg >= cycle) thetaDeg -= cycle;

        const double gasSpeed = 0.86 + 0.18 * heat;
        for (auto& h : headers) { h.pipe.arrive(gasSpeed); h.U = 0; }
        for (auto& b : banks) for (auto& p : b.pipes) p.arrive(gasSpeed);

        double torque = 0, knock = 0, runnerFlow = 0;
        for (auto& c : cyls) {
            if (spec.kind == Kind::TwoStroke) stepTwoStroke(c, dTheta, torque, knock, runnerFlow);
            else                              stepFourStroke(c, dTheta, torque, knock, runnerFlow);
        }

        if (spec.pumpInjector) running += ((starter > 0 || catchT > 0 ? 0.0 : 1.0) - running) * DT * 24;
        stepIntake(runnerFlow, in);
        stepExhaust(exL, exR);
        if (spec.flap) exL = exR = flapSound();
        stepCrank(torque);
        stepMechanical(knock, mech);

        hush += ((overrun && !plain ? 0.3 : 1) - hush) * DT * (thrLP > 0.05 ? 30 : 2);       // an engine coasting with the gas shut is quiet
        exL *= hush * gEx * spec.exLevel; exR *= hush * gEx * spec.exLevel;
        in = in * gIn * spec.inLevel + blowerSound();
        if (spec.propeller) { double p = propSound(); exL += p; exR += p; }
    }

private:
    struct Cylinder {
        CylSpec s{};
        int header = 0;
        double V = 0, P = PATM, T = 400, m = 0, mf = 0;   // volume, pressure, temp, mass, fresh mass
        double back = 0;                                   // burnt gas pushed back into the intake
        double Q = 0, xb = 0, burnStart = 0, burnDur = 50; // heat release
        bool   armed = true, burning = false;
        double Ux = 0;                                     // last exhaust flow
        double trim = 1;                                   // each cylinder is a little different
        double Pcc = PATM;                                 // crankcase pressure (two-stroke)
        double lastPh = 0;
        Pipe   runner;
    };
    struct Header { Pipe pipe; int bank = 0; double U = 0, Ulast = 0; };
    struct Bank {
        std::vector<Pipe> pipes;
        std::vector<int>  heads;
        OnePole tip, n1, n2, air;
        double flow = 0, fuel = 0, popEnv = 0, popTail = 0, popAmp = 0, popRise = 0, popTau = 0.002, panL = 0.7, panR = 0.7;
        double pj = 0, fIn = 0;
    };

    std::vector<Cylinder> cyls;
    std::vector<Header>   headers;
    std::vector<Bank>     banks;
    Pipe duct;
    OnePole ductTip, inNoise;
    Rng rng;
    Rng camNoise{0x94ac3721u};
    double cam = 0, seat = 0;                     // injector knock: cam load, needle closing
    Biquad head, needle;

    double cycle = 720, norm = 1;             // shaft degrees per cycle; scale to 4-stroke degrees
    double Vd = 0, Vc = 0, crankR = 0, rodL = 0, pistonA = 0;
    double Aex = 0, Ain = 0, Athr = 0, Vpl = 0;

    double omega = 0, thetaDeg = 0;
    double pedal = 0, thr = 0, thrLP = 0, idleTrim = 0.02, idleAir = 0, idleSpark = 1, rateLP = 0, lastRpm = 0;
    double gasTarget = 0, want = 0;
    double pPlenum = PATM, boost = 0, turbo = 0, exFlow = 0, exFlowRef = 1, throttleFlow = 0;
    bool   plain = spec.flap || spec.plain;
    double loose = spec.plain ? 1 : 0;                             // how much of spec.bare is heard now
    double running = 0;                           // pump injectors: silent (0) while cranking, else 1
    double whir = 0, ease = 1;                    // ease: 0 lets a diesel knock and hiss in full, see stepExhaust()
    double fresh = 0;                             // 1 = the plain mix while cranking, gone 1.5 s after the engine runs
    double air = 1, hush = 1, warm = 1, calm = 0.2, rush = 0, rushRef = 1, exDull = 1, exBright = 1, inDull = 1, inBright = 1;     // flow noise, see stepExhaust()
    double heat = 0.4, torqueLP = 0, peakTorque = 100;
    bool   ignition = false;
    bool   firstFuel = false;
    double catchT = 0, starter = 0, coasting = 0, fuelCut = 0, limitHold = 0;
    bool   settling = false;                      // from cranking until the revs are down or the gas is touched
    bool   limiting = false, overrun = false, cutSpark = false;
    bool   holdRpm = false;
    // following the vehicle
    int    gear = 0;
    bool   shifting = false, shiftsUp = false;
    double shiftT = 0, vel = 0, topGearShare = 1;
    double targetOmega = 0, aim = 0, lead = 0;    // the vehicle's crank speed: as given, smoothed, and as the engine can follow it
    double led = 0;                               // 1 = turned by the vehicle, 0 = running free (idling, cranking, switched off)
    double limiterDip = 0, revRate = 1000;        // rad/s^2 the crank can gain or lose
    double bovPhase = 0, bovT = 0, bovAmp = 0, lastThr = 0;
    double motor = 0, phTurbo = 0, phBlower = 0, phGear = 0, phStart = 0, phProp = 0;
    OnePole bovLp, bovHp, propLp, propHp, whLp;
    double clunk = 0;
    double wob = 0;

    // loose flap
    double push = 0, gut = 0, tank = 1, flapX = -1, flapV = 0, flowWas = 0, leak = 0, grip = 1;
    OnePole sway, soft, wet;
    Biquad cheeks;

    Biquad res[3], housing;
    double tick = 0, ringing = 0; OnePole wobble, tickLp, knockHp, mechLp, ringLp1, ringLp2;

    double gEx = 1, gIn = 1, gMech = 1;

    // ---- construction --------------------------------------------------------
    void build() {
        const int n = static_cast<int>(spec.cyl.size());
        cycle = spec.kind == Kind::Rotary ? 1080 : (spec.kind == Kind::TwoStroke ? 360 : 720);
        norm  = spec.kind == Kind::Rotary ? 720.0 / 1080.0 : 1.0;
        Vd = spec.litres * 1e-3 / n;
        if (spec.kind == Kind::Rotary) Vd = spec.litres * 1e-3 / (n / 3.0);     // three faces per rotor
        Vc = Vd / (spec.compression - 1);
        const double bore = std::cbrt(4 * Vd * spec.boreStroke / PI);
        pistonA = PI * bore * bore / 4;
        crankR = Vd / pistonA / 2;
        rodL = crankR * 2 * spec.rodRatio;
        Aex = 0.120 * pistonA * spec.breath;
        Ain = 0.155 * pistonA * spec.breath;
        const int breathers = spec.kind == Kind::Rotary ? n / 3 : n;
        // Few cylinders share a throttle poorly (their intake strokes do not overlap), so it must be larger.
        Athr = 0.085 * pistonA * breathers * spec.breath * std::pow(std::max(1.0, 4.0 / breathers), 0.7);
        if (spec.kind == Kind::TwoStroke) Athr *= 1.4;
        Vpl = spec.plenum * 1e-3;

        const double cEx = 575, rhoEx = 0.40, cIn = 345, rhoIn = 1.19;

        int nb = 0;
        for (auto& c : spec.cyl) nb = std::max(nb, c.bank + 1);
        banks.resize(nb);
        const double Sh = PI * spec.headerDia * spec.headerDia / 4;

        cyls.resize(n);
        for (int i = 0; i < n; ++i) {
            Cylinder& c = cyls[i];
            c.s = spec.cyl[i];
            c.trim = 1 + 0.012 * rng.bi();
            c.V = volume((cycle - c.s.fireDeg) * norm); c.m = PATM * c.V / (RGAS * 400);   // where the first step finds it
            const double Sr = 0.28 * pistonA * spec.breath;
            c.runner.init(spec.runnerLen * (1 + 0.008 * rng.bi()), Sr, cIn, rhoIn, 6500, 1.0, 0);   // no broadband loss: it would act as an air leak
            int h = c.s.header;
            if (h < 0) h = static_cast<int>(headers.size());
            if (h >= static_cast<int>(headers.size())) {
                headers.resize(h + 1);
                headers[h].bank = c.s.bank;
                headers[h].pipe.init(c.s.headerLen * (1 + 0.004 * rng.bi()), Sh, cEx * 1.06, rhoEx, 14000, 0.985, spec.steep);
                banks[c.s.bank].heads.push_back(h);
            }
            c.header = h;
        }
        for (int b = 0; b < nb; ++b) {
            Bank& bk = banks[b];
            for (auto& p : spec.exhaust) {
                bk.pipes.emplace_back();
                // small left/right length differences keep the two tips from sounding cloned
                bk.pipes.back().init(p.len * (1 + 0.035 * b / std::max(1, nb)), PI * p.dia * p.dia / 4,
                                     cEx * 0.95, rhoEx, p.lossHz, p.gain, spec.steep);
            }
            const double rTip = spec.exhaust.back().dia / 2;
            bk.tip.set(clampd(0.18 * cEx / rTip, 800, 9000));
            bk.n2.set(260); bk.air.set(spec.airHz);
            const double pan = nb == 1 ? 0 : (2.0 * b / (nb - 1) - 1) * 0.55;
            bk.panL = std::cos((pan + 1) * PI / 4); bk.panR = std::sin((pan + 1) * PI / 4);
        }

        duct.init(spec.ductLen, Athr * 1.7, cIn, rhoIn, 7000, 0.97, 0);
        ductTip.set(clampd(0.18 * cIn / std::sqrt(Athr * 1.7 / PI), 500, 6000));
        exDull = inDull = lpCoef(1200); exBright = lpCoef(3200); inBright = lpCoef(3500);

        for (int i = 0; i < 3; ++i) res[i].bandpass(spec.block[i], i == 0 ? 2.2 : 3.0, SR);
        if (spec.pumpInjector) { head.bandpass(690, 1.1, SR); needle.bandpass(2150, 1.4, SR); }
        wobble.set(12); housing.bandpass(1000, 1.0, SR); tickLp.set(5500); knockHp.set(700); mechLp.set(9000); ringLp1.set(1000); ringLp2.set(1000);
        kOpen = lpCoef(25); kClose = lpCoef(spec.shiftTime < 0.1 ? 18 : 11);
        bovLp.set(5200); bovHp.set(900); propLp.set(700); propHp.set(60); whLp.set(9000);
        sway.set(2.5); soft.set(2600); wet.set(3500); cheeks.bandpass(250, 1.1, SR);

        const double perCycle = spec.kind == Kind::TwoStroke ? 2 : 1;
        const double shown = spec.litres * (spec.kind == Kind::Rotary ? 2 : 1);
        peakTorque = 95 * shown * perCycle * (1 + 0.8 * spec.boostBar);
        exFlowRef = shown * 1e-3 * perCycle * 1.1 * spec.redline / 120 * 0.42;
        rushRef = exFlowRef / 0.42 * 0.7 * (1 + spec.boostBar);
        calm = plain ? 1 : 0.20;
        revRate = 0.7 * peakTorque / spec.inertia;
    }

    // Run on a virtual dyno for a moment and set each microphone to the same level,
    // so exLevel / inLevel / mechLevel mean the same thing for every engine.
    void calibrateLevels() {
        Engine t(spec, false);
        t.ignition = true; t.holdRpm = true; t.gasTarget = t.pedal = 1; t.heat = 1; t.turbo = 1;
        t.omega = spec.redline * 0.7 * 2 * PI / 60;
        double e = 0, i = 0, m = 0; int k = 0;
        OnePole hL, hR, hI; hL.set(35); hR.set(35); hI.set(35);
        const int warm = static_cast<int>(SR * 0.45), total = static_cast<int>(SR * 0.85);
        t.spec.exLevel = t.spec.inLevel = t.spec.mechLevel = 1; t.muteExtras = true;
        for (int s = 0; s < total; ++s) {
            double a, b, c, d; t.step(a, b, c, d);
            a = hL.hp(a); b = hR.hp(b); c = hI.hp(c);
            if (s > warm) { e += a * a + b * b; i += c * c; m += d * d; ++k; }
        }
        gEx = 1 / std::sqrt(e / k + 1e-12);
        gIn = 1 / std::sqrt(i / k + 1e-12);
        gMech = 1 / std::sqrt(m / k + 1e-12);
    }
    bool muteExtras = false;

    // ---- geometry ------------------------------------------------------------
    double volume(double deg) const {
        const double a = deg * PI / 180;
        if (spec.kind == Kind::Rotary) return Vc + Vd * 0.5 * (1 - std::cos(a));
        const double s = crankR * std::sin(a);
        return Vc + pistonA * (crankR + rodL - crankR * std::cos(a) - std::sqrt(rodL * rodL - s * s));
    }
    // Opening of a valve (smooth cam) or port (quick, square-ish) at an angle, 0..1.
    double opening(double ph, double open, double close) const {
        double u = (ph - open) / (close - open);
        if (u <= 0 || u >= 1) return 0;
        double s = std::sin(PI * u);
        return spec.kind == Kind::FourStroke ? s * s * (1.35 - 0.35 * s * s) : std::sqrt(s);
    }

    // ---- the driver's foot ------------------------------------------------------------
    static double travel(double now, double to, double secondsUp, double secondsDown) {
        return now + clampd(to - now, -DT / secondsDown, DT / secondsUp);
    }
    void start() { ignition = true; starter = 5.0; catchT = 0.45 + 0.5 * rng.uni(); }
    void pedals() { pedal = travel(pedal, gasTarget, spec.pedalTime, spec.pedalTime * 0.55); }

    // ---- gear changes: the vehicle shifts at once, this is what the gas pedal does meanwhile ----
    void beginShift(int to) {
        shiftsUp = to > gear; shiftT = 0;
        shifting = to > 0 && gear > 0 && spec.shiftTime > 0;
        gear = to;
        if (!shifting) clunk = 6.0;
    }
    void gearbox() {
        want = pedal; cutSpark = false;
        if (!shifting) return;
        shiftT += DT;
        const bool matched = std::fabs(omega - targetOmega) < 0.03 * spec.redline * 2 * PI / 60;
        if (shiftT > spec.shiftTime && (matched || shiftT > spec.shiftTime + 0.35)) {
            shifting = false;
            clunk = 6.0 + 9.0 * pedal;                                                     // dogs / synchros engaging
        } else if (!shiftsUp) want = std::max(pedal, 0.35);                                // down: blip the gas to match revs
        else if (spec.shiftTime < 0.1) cutSpark = true;                                    // quick-shift, foot stays down
        else want = 0;                                                                     // foot lifts
    }

    // ---- idle control, limiter, turbo --------------------------------------------------
    void controls() {
        const double r = rpm(), red = spec.redline;
        thrLP += (want > thrLP ? kOpen : kClose) * (want - thrLP);

        // Idle governor: bleeds in just enough air (diesel: fuel) to keep the engine turning.
        const double err = clampd((spec.idle - r) / spec.idle, -1, 1);
        rateLP += ((r - lastRpm) / (DT * spec.idle) - rateLP) * DT * 12;    // idle speeds gained per second
        lastRpm = r;
        if (ignition && !holdRpm && r < spec.idle * 2.2 && thrLP < 0.03 && catchT <= 0 && led < 0.5)
            idleTrim = clampd(idleTrim + clampd(err, -0.3, 0.4) * DT * (spec.diesel ? 0.35 : 0.014), 0.0005, spec.diesel ? 0.45 : 0.08);
        // A cold diesel gets a rich shot of fuel until it first reaches idle.
        if (starter > 0) firstFuel = spec.diesel && !plain;
        if (firstFuel && r > spec.idle * 0.97) { firstFuel = false; idleTrim = std::max(idleTrim, 0.16); }
        if (spec.diesel) { thr = clampd(std::max(thrLP, clampd(idleTrim + 0.30 * err, 0, 0.5)), 0, 1); idleAir = 0; }
        else             { thr = clampd(thrLP, 0, 1); idleAir = clampd(idleTrim + 0.012 * err - 0.002 * rateLP, 0, 0.12); }
        if (firstFuel) thr = std::max(thr, clampd(1.3 - 1.17 * r / spec.idle, 0.16, 0.7));      // full fuel first, eased down on the way to idle
        idleSpark = (r < spec.idle * 1.5 || settling) && thr < 0.05 ? clampd(1 + 2.5 * err, 0.45, 1.25) : 1;
        if (!ignition) thr = idleAir = 0;

        // Rev limiter: cuts the spark until the revs have dropped a little, see stepCrank().
        const double lim = red;
        if (limiting) { limitHold -= DT; if (limitHold <= 0 && r < lim * 0.978) limiting = false; }
        else if (r > lim && !holdRpm) { limiting = true; limitHold = 0.012; }

        // Overrun: most injected engines stop fuelling when you lift off, and ease it back in near idle.
        settling = starter > 0 || catchT > 0 || (settling && want < 0.02 && (warm < 1 || r > spec.idle * 1.5));
        overrun = !settling && want < 0.02 && thrLP < 0.08 && !spec.diesel && r > spec.idle * (overrun ? 1.5 : 2.0);
        fuelCut = clampd(fuelCut + DT * (overrun ? 7.0 : (want > 0.02 ? -40.0 : -4.0)), 0, 1);
        coasting = plain ? 0 : overrun || fuelCut > 0 ? coasting + DT : 0;
        if (catchT > 0) catchT -= DT;                                   // still cranking, not caught yet
        spark = ignition && !cutSpark && !limiting && catchT <= 0;

        if (starter > 0) { starter -= DT; if (r > spec.idle * 0.7) starter = 0; }
        else if (ignition && !holdRpm && r < spec.idle * 0.35) starter = 2.0;          // about to stall: crank it again

        // Forced induction
        if (spec.blown == Blown::Turbo) {
            double drive = clampd(exFlow / exFlowRef, 0, 1.6);
            double target = std::min(1.0, std::pow(drive, 0.8) * (0.25 + 0.75 * thr));
            double tau = (target > turbo ? 0.55 : 0.85) * spec.spool;
            turbo += (target - turbo) * DT / tau;
            boost = spec.boostBar * 1e5 * turbo * turbo;
            if (lastThr - thrLP > 0.35 && boost > 0.22e5 && bovT <= 0 && spec.bov != Valve::None) {
                bovT = spec.bov == Valve::BlowOff ? 0.55 : 0.95;
                bovAmp = clampd(boost / (spec.boostBar * 1e5), 0, 1); bovPhase = 0;
                if (spec.bov == Valve::BlowOff) turbo *= 0.8;
            }
            lastThr += (thrLP - lastThr) * DT * 9;
        } else if (spec.blown == Blown::Roots) {
            boost = spec.boostBar * 1e5 * smooth01(thr * 1.3) * clampd(r / red * 1.8, 0, 1);
        }
        double load = clampd(exFlow / exFlowRef, 0, 1);
        heat += (load - heat) * DT * 1.2;
    }
    bool spark = false;
    double kOpen = 0, kClose = 0;                                       // throttle plate speed

    // ---- combustion ------------------------------------------------------------
    // Called once per cycle: decides how much heat this charge will release and when.
    void armCombustion(Cylinder& c) {
        const double n = clampd(rpm() / spec.redline, 0, 1);
        const double fresh = clampd(c.mf / std::max(c.m, 1e-9), 0, 1), residual = 1 - fresh;
        const double fuelMix = 2.55e6;                                   // J per kg of mixture
        double eff = 1, late = 0;
        c.burning = false;

        if (spec.diesel) {
            if (!ignition || limiting || catchT > 0) return;
            double full = c.mf * 1.75e6;
            c.Q = full * std::min(1.0, thr) * (1 + spec.burnVar * rng.gauss()) * c.trim;
            if (rpm() > spec.redline * 0.97) c.Q *= clampd((spec.redline * 1.03 - rpm()) / (spec.redline * 0.06), 0, 1);
            c.burnStart = -9 - 7 * n; c.burnDur = 62;
            c.burning = c.Q > 0; c.xb = 0;
            c.mf *= 1 - 0.9 * clampd(c.Q / std::max(full, 1e-9), 0, 1);      // oxygen used up
            return;
        }
        // Exhaust gas left in the cylinder slows and sometimes kills the burn -> lumpy idle.
        double dil = clampd((residual - 0.16) / 0.40, 0, 1);
        // Combustion is steadier at full load than at idle, but no two burns are alike.
        const double steady = 1 - 0.65 * clampd(pPlenum / PATM, 0, 1), luck = clampd(rng.gauss(), -2.5, 2.5), least = plain ? 0 : 1 - loose;
        const double vary = spec.kind == Kind::Rotary ? 0 : 0.14 * least;              // more would stall the Rotary
        eff = 1 - 0.45 * dil + (std::max(vary, spec.burnVar * steady * 1.4) + 0.16 * dil) * luck;
        bool fire = spark && !(rng.uni() < (dil - 0.62) * 0.9);

        if (fire && fuelCut > 0) {
            // For a second after lifting, a crackle tune fires a few cylinders very late, straight into the exhaust.
            const double crackle = spec.crackle * std::max(0.0, 1 - coasting);
            if (rng.uni() < crackle * 0.45 * fuelCut) { late = 48 + 25 * rng.uni(); eff *= 0.95; }
            else if (rng.uni() < fuelCut) { banks[c.s.bank].fuel += c.mf * crackle * 0.6; return; }
        }
        if (!fire) {
            if (catchT <= 0) banks[c.s.bank].fuel += c.mf * (0.25 + spec.crackle);        // unburnt mixture leaves
            return;
        }
        c.Q = c.mf * fuelMix * clampd(eff, 0.1, 1.25) * c.trim * idleSpark;
        double adv = 9 + 17 * n + 6 * (1 - clampd(pPlenum / PATM, 0, 1)) - 6 * dil;
        if (spec.boostBar > 0) adv -= 5 * boost / (spec.boostBar * 1e5);
        c.burnStart = -adv + late - 7 * least * luck;                                  // a weak burn is also a late one
        c.burnDur = spec.burnDur * (1 + 0.55 * dil) * (1 + 0.08 * steady * rng.gauss());
        c.burning = true; c.xb = 0;
        c.mf *= 0.02;                                                    // burnt: no longer fresh mixture
    }

    double burnHeat(Cylinder& c, double ph) {                            // ph: -360..360 around TDC
        if (!c.burning || ph < c.burnStart) return 0;
        double u = (ph - c.burnStart) / c.burnDur, x;
        if (u >= 1) { x = 1; c.burning = false; }
        else {
            x = 1 - std::exp(-6 * u * u * u);
            if (spec.diesel) {                                           // premixed "clack", then the slow burn
                double p = clampd(u / 0.085, 0, 1);
                double share = 0.34 - 0.20 * thr;
                x = share * p * p * (3 - 2 * p) + (1 - share) * (1 - std::exp(-4.6 * u));
            }
        }
        double dq = c.Q * std::max(0.0, x - c.xb);
        c.xb = std::max(c.xb, x);
        return dq;
    }

    // Shared by all engine types: compression/expansion, heat release, wall losses, crank torque.
    void compress(Cylinder& c, double Vn, double ph, double dTheta, double under, double& torque, double& knock) {
        const double P0 = c.P, r = (Vn - c.V) / Vn;
        c.P *= 1 - GAM * r + 0.5 * GAM * (GAM - 1) * r * r;
        double dq = burnHeat(c, ph);
        c.T = c.P * Vn / (c.m * RGAS);
        const double hA = 1500 * pistonA * (0.25 + c.P * 4e-7) * (0.4 + omega * 2.2e-3);
        dq -= hA * (c.T - 460) * DT * 2.2;
        c.P += (GAM - 1) * dq / Vn;
        if (c.P < 3000) c.P = 3000;
        if (dTheta > 1e-7) torque += (0.5 * (P0 + c.P) - under) * (Vn - c.V) / dTheta;
        knock += c.P - P0;
        c.V = Vn;
    }

    void exhaustFlow(Cylinder& c, double A) {
        Header& h = headers[c.header];
        if (A <= 1e-9) { c.Ux = 0; return; }
        double Up;
        const double Pp = PATM + 2 * h.pipe.outB + h.pipe.Z * (h.Ulast - c.Ux);
        const double md = valveFlow(c.P, c.T, c.V, Pp, 850, h.pipe.Z, A, Up);
        moveMass(c, md, 850, 0);
        Up *= (1 + 0.04 * rush * spec.exNoise * rng.bi());        // turbulent jet at the valve
        c.Ux = Up; h.U += Up;
        exFlow += std::max(0.0, md) * DT * 6;
    }

    // Move mass across a cylinder boundary (md > 0 leaves). fresh: share of incoming gas that can burn.
    void moveMass(Cylinder& c, double md, double Tin, double fresh) {
        const double dm = md * DT;
        if (dm >= 0) {
            double f = std::min(0.5, dm / c.m);
            c.P -= GAM * RGAS * c.T * dm / c.V;
            // Two-stroke ports aim the fresh charge away from the exhaust, so mostly burnt gas leaves first.
            const double lost = spec.kind == Kind::TwoStroke ? 0.3 : 1.0;
            c.m *= 1 - f; c.mf = std::min(c.mf * (1 - f * lost), c.m * 0.97);
        } else {
            c.P -= GAM * RGAS * Tin * dm / c.V;
            c.m -= dm; c.mf -= dm * fresh;
        }
        c.P = std::max(c.P, 3000.0);
        c.T = c.P * c.V / (c.m * RGAS);
    }

    // ---- four-stroke piston and rotary -------------------------------------------
    void stepFourStroke(Cylinder& c, double dTheta, double& torque, double& knock, double& runnerFlow) {
        double sh = thetaDeg - c.s.fireDeg;
        if (sh < 0) sh += cycle;
        const double a = sh * norm;                                      // 0..720, 0 = firing TDC
        const double ph = a > 360 ? a - 720 : a;
        if (c.lastPh < -75 && ph >= -75) armCombustion(c);
        if (spec.pumpInjector && running > 0 && !muteExtras) {
            // Injector follower load, then needle closure.
            if (c.lastPh < -14 && ph >= -14)
                cam += running * c.trim * (0.8 + 0.3 * camNoise.bi());
            if (c.lastPh < 8 && ph >= 8 && c.Q > 0 && c.burning)
                seat += running * (0.6 + 0.8 * thr) * (1 + 0.25 * camNoise.bi());
        }
        valveTicks(c, a);
        c.lastPh = ph;

        compress(c, volume(a), ph, dTheta, PATM, torque, knock);
        exhaustFlow(c, Aex * opening(a, spec.evo, spec.evc));

        c.runner.arrive(1.0);
        double Up = 0;
        const double Aiv = Ain * opening(a, spec.ivo, spec.ivc);
        if (Aiv > 1e-9) {
            const double Pp = PATM + 2 * c.runner.outB;
            const double md = valveFlow(c.P, c.T, c.V, Pp, 315, c.runner.Z, Aiv, Up);
            intakeMass(c, md);
        }
        finishRunner(c, Up, runnerFlow);
    }

    void intakeMass(Cylinder& c, double md) {
        if (md >= 0) { c.back += md * DT * (1 - c.mf / c.m); moveMass(c, md, 315, 1); }
        else {
            double burnt = std::min(c.back, -md * DT);                    // re-breathes its own exhaust first
            c.back -= burnt;
            moveMass(c, md, 315 + 250 * burnt / std::max(1e-12, -md * DT), 1 - burnt / std::max(1e-12, -md * DT));
        }
    }
    void finishRunner(Cylinder& c, double Up, double& runnerFlow) {
        const double plen = pPlenum - PATM;
        const double inF = c.runner.outB + c.runner.Z * Up;
        const double inB = plen - c.runner.outF;
        runnerFlow += (c.runner.outF - inB) * c.runner.Y;
        c.runner.send(inF, inB);
    }

    // ---- two-stroke: ports plus crankcase pumping ----------------------------------
    void stepTwoStroke(Cylinder& c, double dTheta, double& torque, double& knock, double& runnerFlow) {
        double a = thetaDeg - c.s.fireDeg;
        if (a < 0) a += 360;
        const double ph = a > 180 ? a - 360 : a;
        if (c.lastPh < -75 && ph >= -75) armCombustion(c);
        c.lastPh = ph;

        const double Vn = volume(a);
        const double Vcc = 2.5 * Vd - (Vn - Vc), VccOld = 2.5 * Vd - (c.V - Vc);
        c.Pcc *= std::pow(VccOld / Vcc, 1.35);
        compress(c, Vn, ph, dTheta, c.Pcc, torque, knock);
        exhaustFlow(c, Aex * 2.3 * opening(a, spec.evo, 360 - spec.evo));

        // transfer ports: crankcase -> cylinder
        const double At = Ain * 1.9 * opening(a, spec.ivo, 360 - spec.ivo);
        if (At > 1e-9) {
            double U;
            const double md = valveFlow(c.P, c.T, c.V, c.Pcc, 330, GAM * c.Pcc * DT / Vcc, At, U);
            intakeMass(c, md);
            c.Pcc += GAM * RGAS * 330 * md * DT / Vcc;
        }
        // reed valve: intake -> crankcase, one way only
        c.runner.arrive(1.0);
        double Up = 0;
        const double Pp = PATM + 2 * c.runner.outB;
        if (Pp > c.Pcc) {
            const double md = valveFlow(c.Pcc, 330, Vcc, Pp, 305, c.runner.Z, Ain * 1.1, Up);
            c.Pcc -= GAM * RGAS * 305 * md * DT / Vcc;
        }
        finishRunner(c, Up, runnerFlow);
    }

    // ---- intake manifold, throttle and air inlet -------------------------------------
    void stepIntake(double runnerFlow, double& in) {
        duct.arrive(1.0);
        // The duct's engine end is at the throttle, its far end is the open inlet.
        const double open = spec.diesel ? 1.0 : std::min(1.0, 0.0004 + idleAir + std::pow(thr, 1.7));
        double Ud = 0;
        const double md = valveFlow(pPlenum, 320, Vpl, PATM + boost + 2 * duct.outB, 310, duct.Z, Athr * open, Ud);
        const double Pup = md >= 0 ? pPlenum : PATM + boost + 2 * duct.outB;
        pPlenum += 1.4 * DT / Vpl * (runnerFlow * pPlenum - md / std::max(1e-3, Pup) * RGAS * 312 * Pup);
        if (omega < 5) pPlenum += (PATM - pPlenum) * DT * 3;
        pPlenum = clampd(pPlenum, 0.12 * PATM, 6 * PATM);
        throttleFlow += 0.02 * (-md - throttleFlow);

        inNoise.a = inDull + (inBright - inDull) * rush;
        const double hiss = inNoise.lp(rng.bi()) * std::fabs(Ud) * duct.Z * 0.05 * rush;
        const double back = -ductTip.lp(duct.outF) * 0.96;
        const double inside = muteExtras || plain ? 0 : ease * (1 - loose);          // levels are set with the plain hiss
        in = duct.outF + back + hiss * (1 - inside);
        duct.send(duct.outB + duct.Z * Ud + hiss * inside, back);
    }

    // ---- exhaust system ----------------------------------------------------------------
    void stepExhaust(double& exL, double& exR) {
        exL = exR = 0;
        exFlow -= exFlow * DT * 6;
        // 0 with no flow, 1 from about 70% of the redline at full load.
        fresh = plain || spec.diesel ? 0 : starter > 0 || catchT > 0 ? 1 : std::max(0.0, fresh - DT / 1.5);
        const double pull = clampd(exFlow / rushRef, 0, 1), load = inCabin || plain ? 1 : std::max(pull, fresh);
        if (!plain) loose += (spec.bare * clampd(2 * pull - 1, 0, 1) - loose) * DT / 0.4;
        // A diesel knocks and hisses in full, except rolling along with little gas.
        ease = plain ? 0 : !spec.diesel ? 1 - fresh : inCabin ? 0 : clampd(vel / 5, 0, 1) * clampd(2 - 2 * load, 0, 1);
        // Turbulence grows faster than the flow and gets brighter with it. Some is always left,
        // but it takes 2 s to build up after a start.
        warm = plain ? 1 : starter > 0 || catchT > 0 ? 0 : std::min(1.0, warm + DT / 2);
        const double least = 0.20 + 0.24 * warm;
        calm += (least + (1 - least) * load * load - calm) * DT / 0.15;
        rush = load + ease * (calm - load);
        if (spec.pumpInjector && !muteExtras) rush += running * (0.09 + 0.59 * pull - rush);
        air += ((catchT > 0 ? 0.3 : 1) - air) * DT * 20;                         // only a little air moves before the first burn
        rush *= air;
        const double bright = exDull + (exBright - exDull) * rush;
        // An open pipe end sends the lowest notes back in. The faster the gas, the more of them escape.
        const double held = (0.12 - 0.064 * ease) * (1 - load), burble = 1 + ease * (1 - load) * (1 - load);      // burble: the pulses stand out more at low load
        for (auto& b : banks) {                                            // headers meet at the collector
            Pipe& p0 = b.pipes[0];
            double num = p0.Y * p0.outB, den = p0.Y;
            for (int h : b.heads) { num += headers[h].pipe.Y * headers[h].pipe.outF; den += headers[h].pipe.Y; }
            b.pj = (2 * num + afterfire(b)) / den;
        }
        const size_t np = banks[0].pipes.size();
        for (auto& b : banks) for (int h : b.heads) {
            Header& H = headers[h];
            H.pipe.send(H.pipe.outB + H.pipe.Z * H.U, b.pj - H.pipe.outF);
            H.Ulast = H.U;
        }
        for (auto& b : banks) b.fIn = b.pj - b.pipes[0].outB;

        for (size_t k = 0; k < np; ++k) {
            if (k + 1 < np) {
                double avg = 0;
                for (auto& b : banks) {
                    Pipe &p = b.pipes[k], &q = b.pipes[k + 1];
                    b.pj = 2 * (p.Y * p.outF + q.Y * q.outB) / (p.Y + q.Y);
                    avg += b.pj;
                }
                avg /= static_cast<double>(banks.size());
                const double mix = static_cast<int>(k) == spec.crossAfter ? spec.crossMix : 0;
                for (auto& b : banks) {
                    Pipe &p = b.pipes[k], &q = b.pipes[k + 1];
                    const double pj = b.pj + mix * (avg - b.pj);
                    const double nextIn = pj - q.outB;
                    p.send(b.fIn, pj - p.outF);
                    b.fIn = nextIn;
                }
            } else {
                for (auto& b : banks) {                                    // the tailpipe tip
                    Pipe& p = b.pipes[k];
                    const double low = b.tip.lp(p.outF), back = -low * 0.88;
                    double rad = (p.outF - low) * burble + (0.12 - held) * low;
                    const double flow = std::fabs(p.outF - back);
                    b.flow += (flow - b.flow) * DT * 6;
                    const double gust = 0.8 * ease * (1 - load), puff = 1 - gust + gust * std::min(flow / (b.flow + 1e-9), 4.0);   // at low load it hisses in puffs
                    b.n1.a = bright;
                    double nz = b.n1.lp(rng.bi()); nz -= b.n2.lp(nz);
                    nz *= flow * puff * 0.022 * rush * spec.exNoise;
                    const double inside = muteExtras || plain ? 0 : ease * (1 - loose);
                    rad += nz * (1 - inside); b.fIn += nz * inside / burble;      // hiss from inside the tailpipe takes on its sound
                    p.send(b.fIn, back);
                    rad = b.air.lp(rad);
                    exL += rad * b.panL; exR += rad * b.panR;
                }
            }
        }
    }

    // Unburnt mixture lighting up in the hot exhaust: the pops and bangs.
    double afterfire(Bank& b) {
        b.fuel -= b.fuel * DT * 1.6;
        if (b.popEnv < 0.02) {
            const double unit = Vd * 1.2;
            const double f = b.fuel / unit;
            if (f > 0.15 && heat > 0.12 && rng.uni() < DT * std::min(f, 6.0) * 7.0 * (0.15 + spec.crackle)) {
                b.popAmp = std::min(f, 4.0) * (0.25 + rng.uni()) * unit * 55000;
                b.popEnv = b.popTail = 1; b.popRise = 0; b.popTau = 0.0010 + 0.0022 * rng.uni();
                b.fuel *= 0.35;
            }
        }
        if (b.popTail <= 1e-4) return 0;
        b.popEnv  -= b.popEnv * DT / b.popTau;
        b.popTail -= b.popTail * DT / (b.popTau * 4);
        b.popRise += (1 - b.popRise) * DT / 0.00012;
        // The burning pocket swells, then shrinks again as it cools: a crack, not a thud.
        // Limited so it never exceeds a strong blowdown pulse.
        const double swell = (b.popEnv - 0.25 * b.popTail) * b.popRise;
        return clampd(b.popAmp * 1.25 * swell, -0.25, 0.60) * (1 + 0.5 * rng.bi()) * (0.25 + 0.75 * warm) * (plain || spec.kind == Kind::Rotary ? 1 : clampd(rpm() / spec.idle - 1, 0.3, 1));     // softer right after a start and near idle
    }

    // ---- a loose flap ---------------------------------------------------------------------
    // Gas pressure pushes the flap open, the pressure drops, the flap slaps shut, and again.
    // Nothing times it: the pitch comes from its tension, which is never steady.
    double flapSound() {
        const double n = clampd(rpm() / spec.redline, 0, 1);
        tank += DT * (thr > 0.05 ? (0.25 - tank) / 3.0 : (1 - tank) / 1.2);               // a long one runs out of pressure
        if (leak > 0) leak -= DT; else if (thr < 0.05 && rng.uni() < DT * 0.35) leak = 0.05 + 0.15 * rng.uni();
        const double to = std::sqrt(thr) * (1.3 + 1.7 * tank) * (spark ? 1 : 0.3) + (leak > 0 ? 1.25 : 0);
        push += (to - push) * DT / (to > push ? 0.02 : 0.25);

        const double tune = (50 + 45 * n) * (0.45 + 0.35 * std::min(push, 3.0)) * std::exp(30 * sway.lp(rng.bi()));      // Hz
        const double w = 2 * PI * tune, open = 0.1 * std::tanh(25 * std::max(0.0, flapX)), flow = open * std::sqrt(gut);
        gut = std::max(0.0, gut + DT * (90 * (push - gut) - 3500 * flow));
        const bool shut = flapX < 0;
        flapV += DT * (w * w * (gut - grip - flapX * (shut ? 4 : 1)) - w * (shut ? 1.6 : 0.25) * flapV);
        flapX += DT * flapV;
        if (!shut && flapX < 0) grip = 1 + 0.22 * rng.uni() * (rng.uni() < 0.12 * (1.6 - tank) ? 2 : 1);                  // sticks a little differently each time

        const double jet = flow * (1 + 0.10 * wet.lp(rng.bi()));                           // the air is turbulent
        const double y = soft.lp((jet - flowWas) * SR / 2000); flowWas = jet;
        return y + 0.7 * cheeks.run(y);
    }

    // ---- crankshaft ------------------------------------------------------------------------
    void stepCrank(double gasTorque) {
        const double n = omega * 60 / (2 * PI) / spec.redline;
        const double vol = spec.litres * 1e-3 * (spec.kind == Kind::Rotary ? 2 : 1);
        const double fmep = (0.55 + 0.45 * n + 0.75 * n * n) * 1e5 * spec.friction;
        const double strokes = spec.kind == Kind::TwoStroke ? 2 * PI : 4 * PI;
        double T = gasTorque;
        double drag = fmep * vol / strokes;
        if (spec.blown == Blown::Roots) drag += 0.10 * boost * vol / strokes * 4;
        T -= omega > 0.5 ? drag : drag * omega * 2;

        if (starter > 0) {
            const double cranking = 27.0;                                   // rad/s, about 260 rpm
            T += std::max(0.0, cranking * 1.25 - omega) * peakTorque * 0.09;
        }
        torqueLP += (T - torqueLP) * DT * 14;

        double load = 0;
        if (spec.propeller) {
            const double wr = spec.redline * 0.97 * 2 * PI / 60;
            load = peakTorque * 0.92 * (omega / wr) * (omega / wr);
        }
        if (holdRpm) return;
        followVehicle();
        const double free = (T - load) / spec.inertia;
        // Led, the crank keeps the ripple of its own firing strokes around the vehicle's speed.
        const double held = (lead - omega) / 0.004 + (T - torqueLP) / spec.inertia;
        omega = std::max(0.0, omega + (free + (held - free) * led) * DT);
    }

    // The vehicle knows its engine speed only once per physics tick and changes it in jumps.
    // Smooth that, let it change no faster than this engine revs, and bounce on the limiter.
    void followVehicle() {
        const double idleW = spec.idle * 2 * PI / 60, limW = spec.redline * 2 * PI / 60;
        const bool driven = ignition && starter <= 0 && catchT <= 0 && (pedal > 0.02 || targetOmega > idleW * 1.35);
        led = travel(led, driven ? 1 : 0, 0.05, 0.05);
        if (led <= 0) { aim = lead = omega; return; }
        limiterDip = travel(limiterDip, limiting ? 1 : 0, 0.04, 0.04);
        const double to = targetOmega + (std::min(targetOmega, limW * 0.965) - targetOmega) * limiterDip;
        aim  += (to - aim) * DT / 0.012;
        lead += clampd((aim - lead) / 0.012, -revRate, revRate) * DT;
    }

    // ---- valve train, block, starter, gears -----------------------------------------------
    void valveTicks(Cylinder& c, double a) {
        const double prev = c.lastPh < 0 ? c.lastPh + 720 : c.lastPh;
        if (spec.kind != Kind::FourStroke) return;
        const double n = 0.25 + rpm() / spec.redline, loud = spec.diesel || spec.propeller || spec.plain ? n * n : n * (1 + 0.2 * n);
        if (prev < spec.ivc && a >= spec.ivc) tick += loud * (0.7 + 0.5 * rng.uni());
        if (prev < spec.evc && a >= spec.evc && prev > 90) tick += loud * (0.5 + 0.5 * rng.uni());
    }
    void stepMechanical(double knock, double& mech) {
        const double k = knockHp.hp(knock) * 2.2e-4;
        clunk -= clunk * DT * 420;
        // A diesel knocks almost as hard at idle as under load, and the whole block rings with it.
        double low = 1, knocks = k, ring = 0;
        if (spec.diesel && !plain) {
            const double top = 0.7 * spec.redline;
            low = 1 + (std::max(1.0, top / std::max(rpm(), 0.9 * spec.idle)) - 1) * (1 - ease * (0.2 + 0.8 * thrLP));
            const double f = inCabin ? 0 : clampd((low - 1) / (top / spec.idle - 1), 0, 1);      // 1 at idle, 0 at high revs
            knocks *= 1 + 3 * f;
            ringing = std::max(ringing * (1 - DT / 0.014), std::fabs(k));
            ring = ringLp2.lp(ringLp1.lp(rng.bi())) * ringing * 3 * f * (1 + 3 * f) * low;
        }
        const double ex = (knocks + tickLp.lp(tick * (0.6 + rng.bi())) * 2.0) * low + clunk * (0.7 + 0.6 * rng.bi());
        tick -= tick * DT * 2600;
        double y = ring + res[0].run(ex) * 1.2 + res[1].run(ex) + res[2].run(ex) * 0.8;
        mech = mechLp.lp(y) * gMech * spec.mechLevel;
        if (muteExtras) return;
        if (spec.pumpInjector) {
            cam -= cam * DT / 0.007;
            seat -= seat * DT / 0.0016;
            const double rattle = head.run(camNoise.bi() * cam);
            const double tap = needle.run(camNoise.bi() * seat);
            const double speed = rpm() / spec.redline;
            mech *= 1 - running * (0.48 + 0.33 * turbo);
            mech += (0.30 + 1.65 * speed + 0.45 * turbo) * (2.5 * rattle + 1.16 * tap);
        }

        whir += ((starter > 0 && !spec.flap ? 1 : 0) - whir) * DT * (starter > 0 ? 25 : 10);
        if (whir > 1e-3) {                                                  // starter: a small gear driving the flywheel's teeth
            motor += (starter > 0 ? (std::min(omega, 34.0) - motor) * (motor < 24 ? 40 : 9) : -motor * 4) * DT;     // lets go when the engine outruns it, then runs down
            phStart += motor * 10 * DT; if (phStart > 2 * PI) phStart -= 2 * PI;       // 10 motor turns per crank turn
            const double n = rng.bi(), push = clampd(2 - omega / 27, 0.35, 1.3);      // strains against each compression
            const double p = phStart * 9 + 40 * wobble.lp(n);                         // 9 teeth, never perfectly even
            const double teeth = std::sin(p) + 0.5 * std::sin(2 * p + 0.4) + 0.3 * std::sin(3 * p + 1.1);
            const double whine = teeth * (0.30 + 0.15 * (std::sin(phStart) + 0.6 * std::sin(3 * phStart + 1))), brush = 0.6 * n * (1 + 0.5 * std::sin(2 * phStart));
            mech += (0.35 * whine + 0.07 * brush + housing.run(whine + brush)) * 0.046 * push * whir * clampd(omega / 20, 0, 1);
        }
        if (spec.gearWhine > 0 && gear > 0 && !spec.propeller) {            // straight-cut gears
            phGear += lead * topGearShare * (1.6 + 0.12 * gear) * 7.0 * DT;
            if (phGear > 2 * PI) phGear -= 2 * PI * std::floor(phGear / (2 * PI));
            const double l = 0.3 + thr;
            mech += (std::sin(phGear) + 0.4 * std::sin(2 * phGear)) * spec.gearWhine * l * 0.05 * clampd(vel / 25, 0, 1);
        }
    }
    // ---- turbo, blow-off valve, supercharger, propeller ----------------------------------------
    double blowerSound() {
        if (muteExtras || spec.blown == Blown::None) return 0;
        wob += 0.0006 * (rng.bi() - wob);
        double y = 0;
        if (spec.blown == Blown::Turbo) {
            const double rps = (250 + 2150 * turbo) / std::sqrt(spec.spool);      // turbo shaft speed
            phTurbo += rps * (1 + 0.05 * wob) * DT; phTurbo -= std::floor(phTurbo);
            const double lvl = std::pow(turbo, 1.6) * (0.35 + 0.65 * thr);
            y += (std::sin(2 * PI * phTurbo) * 0.55 + 0.30 * std::sin(4 * PI * phTurbo)) * lvl * 0.075 * spec.whistle;
            y += whLp.lp(rng.bi()) * lvl * turbo * 0.045 * spec.whistle;            // compressor rush
            if (bovT > 0) {
                bovT -= DT;
                double nz = bovLp.lp(rng.bi()); nz = bovHp.hp(nz);
                if (spec.bov == Valve::BlowOff) {
                    const double t = 0.55 - bovT;
                    y += nz * bovAmp * std::exp(-t * 8.5) * (1 - std::exp(-t * 220)) * 0.95;
                } else {                                                            // compressor surge: "stu-tu-tu"
                    const double t = 0.95 - bovT;
                    bovPhase += (27 - 15 * t) * DT; bovPhase -= std::floor(bovPhase);
                    const double chop = std::exp(-bovPhase * 5.5) * (1 - std::exp(-bovPhase * 60));
                    y += nz * bovAmp * chop * std::exp(-t * 2.6) * 1.5;
                    y += std::sin(2 * PI * phTurbo * 0.5) * chop * bovAmp * std::exp(-t * 3) * 0.10;
                }
            }
        } else {
            // Meshing rotors: pitch locked to the crank, loudness follows boost.
            phBlower += omega / (2 * PI) * 2.15 * 6 * (1 + 0.004 * wob) * DT; phBlower -= std::floor(phBlower);
            const double p = 2 * PI * phBlower;
            const double lvl = (0.10 + 0.9 * boost / (spec.boostBar * 1e5)) * clampd(rpm() / spec.redline * 1.5, 0, 1);
            y += (std::sin(p) + 0.55 * std::sin(2 * p + 0.7) + 0.32 * std::sin(3 * p + 1.9) + 0.15 * std::sin(4 * p)) * lvl * 0.13 * spec.whistle;
        }
        return y;
    }
    double propSound() {
        if (muteExtras) return 0;
        const double n = rpm() / spec.redline;
        phProp += omega / (2 * PI) * spec.propGear * spec.propBlades * DT;
        if (phProp >= 1) { phProp -= std::floor(phProp); wob = 0.18 * rng.bi(); }
        const double w = 0.11 - 0.05 * clampd(n, 0, 1);                              // sharper near sonic tips
        const double x = (phProp - 0.5) / w, bump = -x * std::exp(-0.5 * x * x);
        const double swish = propHp.hp(propLp.lp(rng.bi())) * (0.35 + 1.4 * std::exp(-0.5 * x * x));
        return (bump * (1 + wob) + swish * 1.6) * std::pow(clampd(n, 0, 1.1), 2.1) * spec.propLevel * 1.3;
    }
};

// =============================================================================
//  5. MICROPHONES, SPACE AND MASTERING
// =============================================================================

enum class Mic { Outside = 0, EngineBay = 1, Cabin = 2 };

class Studio {
public:
    Studio() {
        const double len[4] = {0.0297, 0.0371, 0.0411, 0.0437};
        for (int i = 0; i < 4; ++i) { fdn[i].init(len[i] * RATE); fl[i] = len[i] * RATE; fdLp[i].set(2600, RATE); }
        ground[0].init(400); ground[1].init(400);
        for (int c = 0; c < 2; ++c) {
            dcOut[c].set(30, RATE); boom[c].bandpass(95, 0.9, RATE); wall[c].lowpass(620, 0.6, RATE); exLp[c].lowpass(1500, 0.6, RATE);
        }
        inLp.lowpass(1500, 0.6, RATE); meLp.lowpass(1400, 0.6, RATE);
        // half-band low-pass that takes the 96 kHz simulation down to 48 kHz
        double sum = 0;
        for (int i = 0; i < TAPS; ++i) {
            double x = i - (TAPS - 1) / 2.0;
            double h = x == 0 ? 0.46 : std::sin(PI * 0.46 * x) / (PI * x);
            h *= 0.42 - 0.5 * std::cos(2 * PI * i / (TAPS - 1)) + 0.08 * std::cos(4 * PI * i / (TAPS - 1));
            fir[i] = h; sum += h;
        }
        for (double& h : fir) h /= sum;
    }

    void fadeIn() { fade = 0; }

    void render(Engine& e, float* out, int frames, Mic mic) {
        const int m = static_cast<int>(mic);
        e.inCabin = mic == Mic::Cabin;
        for (int n = 0; n < frames; ++n) {
            for (int k = 0; k < 2; ++k) {
                double a, b, c, d; e.step(a, b, c, d);
                hist[0][pos] = a; hist[1][pos] = b; hist[2][pos] = c; hist[3][pos] = d;
                pos = (pos + 1) % TAPS;
            }
            double s[4] = {0, 0, 0, 0};
            for (int i = 0; i < TAPS; ++i) {
                int j = pos + i; if (j >= TAPS) j -= TAPS;
                for (int q = 0; q < 4; ++q) s[q] += fir[i] * hist[q][j];
            }
            double L, R, wet;
            if (m == 0)      { L = s[0] + 0.55 * s[2] + 0.8 * s[3]; R = s[1] + 0.55 * s[2] + 0.8 * s[3]; wet = 0.16; }
            else if (m == 1) { double x = 1.5 * s[2] + 2.6 * s[3]; L = 0.45 * exLp[0].run(s[0]) + x; R = 0.45 * exLp[1].run(s[1]) + x; wet = 0.10; }
            else {
                double x = 1.2 * inLp.run(s[2]) + 1.2 * meLp.run(s[3]) + 0.10 * s[2];
                L = wall[0].run(s[0]) * 0.85 + 0.05 * s[0] + x; R = wall[1].run(s[1]) * 0.85 + 0.05 * s[1] + x;
                L += 0.9 * boom[0].run(L); R += 0.9 * boom[1].run(R); wet = 0.05;
            }
            // reflection off the ground, then a small diffuse space
            ground[0].write(L); ground[1].write(R);
            if (m == 0) { L += 0.30 * ground[0].read(173); R += 0.30 * ground[1].read(191); }
            double f[4], sum = 0;
            for (int i = 0; i < 4; ++i) { f[i] = fdLp[i].lp(fdn[i].read(fl[i])) * 0.80; sum += f[i]; }
            for (int i = 0; i < 4; ++i) fdn[i].write((i & 1 ? R : L) * 0.5 + f[i] - 0.5 * sum);
            L += wet * (f[0] + f[2] - f[3]) * 1.4; R += wet * (f[1] + f[3] - f[2]) * 1.4;
            L = dcOut[0].hp(L); R = dcOut[1].hp(R);

            // A recorder's level control: idle stays audible, full throttle does not clip.
            const double pk = 0.5 * (L * L + R * R);
            env += (pk > env ? 0.0009 : 0.00010) * (pk - env);
            const double lvl = std::sqrt(env) + 1e-4;
            const double g = std::pow(lvl / 0.9, -0.55) * 0.24;
            gain += 0.002 * (std::min(g, 1.6) - gain);
            fade = std::min(1.0, fade + 1.0 / (0.15 * RATE));                   // a new sound comes in without a click
            L *= gain * fade * 0.92; R *= gain * fade * 0.92;
            out[2 * n]     = static_cast<float>(limit(L));
            out[2 * n + 1] = static_cast<float>(limit(R));
        }
    }

private:
    static constexpr int TAPS = 47;
    double fir[TAPS]{}, hist[4][TAPS]{};
    int pos = 0;
    Delay fdn[4], ground[2];
    double fl[4]{};
    OnePole fdLp[4], dcOut[2];
    Biquad boom[2], wall[2], exLp[2], inLp, meLp;
    double env = 0.0, gain = 0.3, fade = 0;
    static double limit(double x) {                                           // clean to 0.6, then rounds off
        const double a = std::fabs(x);
        if (a <= 0.6) return x;
        const double y = 0.6 + 0.38 * std::tanh((a - 0.6) / 0.38);
        return x < 0 ? -y : y;
    }
};

// =============================================================================
//  6. VOICE: one engine and its microphone
// =============================================================================

class Voice {
public:
    explicit Voice(const EngineSpec& spec) : engine(spec) {}

    // Out of earshot until now: take up what the vehicle does without catching up audibly.
    void listenAnew() { heard = false; }

    // Interleaved stereo at RATE.
    void render(const VehicleState& state, Mic mic, float* out, int frames) {
        if (!heard) {
            heard = true;
            if (state.running) engine.warmStart(state); else engine.standStill();
            studio.fadeIn();
        }
        engine.follow(state);
        // Let the echo of a stopped engine die away, then stop spending time on it.
        stillFrames = engine.isStill() ? std::min(stillFrames + frames, TAIL_FRAMES) : 0;
        if (stillFrames == TAIL_FRAMES) std::fill(out, out + 2 * frames, 0.0f);
        else studio.render(engine, out, frames, mic);
    }

private:
    static constexpr int TAIL_FRAMES = RATE;
    Engine engine;
    Studio studio;
    bool heard = false;
    int stillFrames = TAIL_FRAMES;
};

}  // namespace engine_sound
