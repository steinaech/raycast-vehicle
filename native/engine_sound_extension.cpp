// Gives Godot the engine model as an audio stream. SPDX-License-Identifier: MIT
//
//   EngineSoundStream    AudioStream. Reads an EngineSoundSettings, builds the engine, and takes
//                        what the vehicle does every frame. VehicleEngineSound drives it.
//   EngineSoundPlayback  Runs the engine on the audio thread.
//
// Talks to Godot through its plain C interface (gdextension_interface.h, dumped from Godot 4.8),
// so building needs a C++17 compiler and nothing else. See README.md in this folder.

#include "engine_model.h"
#include "gdextension_interface.h"

#include <atomic>
#include <memory>
#include <mutex>

#if defined(__SSE2__) || defined(_M_X64)
  #include <xmmintrin.h>
  #define HAS_SSE 1
#endif

#if defined(_WIN32)
  #define EXPORTED extern "C" __declspec(dllexport)
#else
  #define EXPORTED extern "C" __attribute__((visibility("default")))
#endif

namespace {

using engine_sound::EngineSpec;
using engine_sound::Mic;
using engine_sound::VehicleState;
using engine_sound::Voice;

// ---- Godot's interface ------------------------------------------------------------------

constexpr int NOTIFICATION_POSTINITIALIZE = 0;
constexpr GDExtensionInt HASH_NOTIFICATION = 4023243586;
constexpr GDExtensionInt HASH_BEGIN_RESAMPLE = 3218959716;
constexpr GDExtensionInt HASH_UNREFERENCE = 2240911060;
constexpr uint32_t PROPERTY_USAGE_DEFAULT = 6;
constexpr size_t VARIANT_SIZE = 24;                                 // bytes, single precision builds

GDExtensionClassLibraryPtr library = nullptr;

struct Interface {
    GDExtensionInterfaceStringNameNewWithLatin1Chars newStringName;
    GDExtensionInterfaceStringNewWithUtf8Chars newString;
    GDExtensionInterfaceVariantGetPtrDestructor destructorOf;
    GDExtensionInterfaceGetVariantFromTypeConstructor toVariantFrom;
    GDExtensionInterfaceGetVariantToTypeConstructor fromVariantTo;
    GDExtensionInterfaceVariantGetNamed getNamed;
    GDExtensionInterfaceVariantGetIndexed getIndexed;
    GDExtensionInterfaceVariantDestroy destroyVariant;
    GDExtensionInterfaceVariantNewNil newNil;
    GDExtensionInterfacePrintErrorWithMessage printError;
    GDExtensionInterfaceClassdbConstructObject3 constructObject;
    GDExtensionInterfaceObjectSetInstance setInstance;
    GDExtensionInterfaceClassdbGetMethodBind getMethod;
    GDExtensionInterfaceObjectMethodBindPtrcall callMethod;
    GDExtensionInterfaceRefSetObject setReference;
    GDExtensionInterfaceClassdbRegisterExtensionClass6 registerClass;
    GDExtensionInterfaceClassdbRegisterExtensionClassMethod registerMethod;
    GDExtensionInterfaceClassdbUnregisterExtensionClass unregisterClass;

    // Null when Godot has no such function, which only a version older than 4.8 lacks.
    bool load(GDExtensionInterfaceGetProcAddress get) {
        bool complete = true;
        const auto find = [&](auto& function, const char* name) {
            function = reinterpret_cast<std::decay_t<decltype(function)>>(get(name));
            complete = complete && function;
        };
        find(newStringName, "string_name_new_with_latin1_chars");
        find(newString, "string_new_with_utf8_chars");
        find(destructorOf, "variant_get_ptr_destructor");
        find(toVariantFrom, "get_variant_from_type_constructor");
        find(fromVariantTo, "get_variant_to_type_constructor");
        find(getNamed, "variant_get_named");
        find(getIndexed, "variant_get_indexed");
        find(destroyVariant, "variant_destroy");
        find(newNil, "variant_new_nil");
        find(printError, "print_error_with_message");
        find(constructObject, "classdb_construct_object3");
        find(setInstance, "object_set_instance");
        find(getMethod, "classdb_get_method_bind");
        find(callMethod, "object_method_bind_ptrcall");
        find(setReference, "ref_set_object");
        find(registerClass, "classdb_register_extension_class6");
        find(registerMethod, "classdb_register_extension_class_method");
        find(unregisterClass, "classdb_unregister_extension_class");
        return complete;
    }
} godot;

class StringName {
public:
    explicit StringName(const char* text) { godot.newStringName(&data, text, false); }
    ~StringName() { godot.destructorOf(GDEXTENSION_VARIANT_TYPE_STRING_NAME)(&data); }
    StringName(const StringName&) = delete;
    StringName& operator=(const StringName&) = delete;
    // Godot keeps one copy of every name, so equal names have equal pointers.
    bool is(GDExtensionConstStringNamePtr other) const { return data == *static_cast<void* const*>(other); }
    GDExtensionStringNamePtr ptr() { return &data; }
private:
    void* data = nullptr;
};

class Variant {
public:
    Variant() { godot.newNil(bytes); }
    ~Variant() { godot.destroyVariant(bytes); }
    Variant(const Variant&) = delete;
    Variant& operator=(const Variant&) = delete;
    explicit Variant(GDExtensionConstTypePtr object) {
        static const auto wrap = godot.toVariantFrom(GDEXTENSION_VARIANT_TYPE_OBJECT);
        wrap(bytes, const_cast<GDExtensionTypePtr>(object));
    }
    // Works for numbers, bools and enums.
    double number() {
        static const auto unwrap = godot.fromVariantTo(GDEXTENSION_VARIANT_TYPE_FLOAT);
        double value = 0;
        unwrap(&value, bytes);
        return value;
    }
    bool read(const char* property, Variant& into) const {
        StringName name(property);
        GDExtensionBool valid = false;
        godot.destroyVariant(into.bytes);
        godot.getNamed(bytes, name.ptr(), into.bytes, &valid);
        return valid;
    }
    bool read(GDExtensionInt index, Variant& into) const {
        GDExtensionBool valid = false, outside = false;
        godot.destroyVariant(into.bytes);
        godot.getIndexed(bytes, index, into.bytes, &valid, &outside);
        return valid && !outside;
    }
private:
    alignas(8) uint8_t bytes[VARIANT_SIZE];
};

void reportError(const char* message, const char* function) {
    // Not __FILE__, which would put the folder of whoever built the library into it.
    godot.printError("EngineSoundStream", message, function, "engine_sound_extension.cpp", __LINE__, false);
}

// ---- EngineSoundSettings to EngineSpec ----------------------------------------------------

// Reads properties and remembers every number, so two settings can be compared.
class SettingsReader {
public:
    explicit SettingsReader(GDExtensionConstTypePtr object) : root(object) {}
    std::vector<double> seen;
    const char* missing = nullptr;

    double number(const char* property) { return numberOf(root, property); }
    int    integer(const char* property) { return static_cast<int>(number(property)); }
    bool   flag(const char* property) { return number(property) != 0; }

    std::vector<double> list(const char* property) {
        Variant values, value;
        std::vector<double> numbers;
        if (!root.read(property, values)) missing = property;
        else for (int i = 0; values.read(i, value); ++i) numbers.push_back(value.number());
        seen.push_back(static_cast<double>(numbers.size()));
        seen.insert(seen.end(), numbers.begin(), numbers.end());
        return numbers;
    }
    std::vector<engine_sound::PipeSpec> pipes(const char* property) {
        Variant sections, section;
        std::vector<engine_sound::PipeSpec> found;
        if (!root.read(property, sections)) missing = property;
        else for (int i = 0; sections.read(i, section); ++i)
            found.push_back({numberOf(section, "length"), numberOf(section, "diameter"),
                             numberOf(section, "damping_frequency"), numberOf(section, "passed_share")});
        return found;
    }
    std::array<double, 3> vector(const char* property) {
        Variant value;
        if (!root.read(property, value)) { missing = property; return {}; }
        return {{numberOf(value, "x"), numberOf(value, "y"), numberOf(value, "z")}};
    }
private:
    Variant root;
    double numberOf(const Variant& owner, const char* property) {
        Variant value;
        if (!owner.read(property, value)) { missing = property; return 0; }
        seen.push_back(value.number());
        return seen.back();
    }
};

EngineSpec readSpec(SettingsReader& from, double idleRpm, double limiterRpm) {
    EngineSpec spec;
    spec.idle = idleRpm;
    spec.redline = limiterRpm;

    spec.kind = static_cast<engine_sound::Kind>(from.integer("cycle"));
    spec.litres = from.number("displacement");
    const std::vector<double> angles = from.list("firing_angles"), banks = from.list("cylinder_banks"),
                              lengths = from.list("header_lengths"), shared = from.list("shared_headers");
    if (!banks.empty() && !lengths.empty())
        for (size_t i = 0; i < angles.size(); ++i)
            spec.cyl.push_back({angles[i], static_cast<int>(banks[i % banks.size()]), lengths[i % lengths.size()],
                                i < shared.size() ? static_cast<int>(shared[i]) : -1});
    spec.boreStroke = from.number("bore_stroke_ratio");
    spec.compression = from.number("compression_ratio");
    spec.rodRatio = from.number("rod_ratio");
    spec.inertia = from.number("flywheel_inertia");
    spec.breath = from.number("breathing");
    spec.friction = from.number("friction");
    spec.diesel = from.flag("diesel");
    spec.pumpInjector = from.flag("pump_injectors");

    spec.evo = from.number("exhaust_opens");
    spec.evc = from.number("exhaust_closes");
    spec.ivo = from.number("intake_opens");
    spec.ivc = from.number("intake_closes");
    spec.burnVar = from.number("burn_variation");
    spec.burnDur = from.number("burn_duration");

    spec.headerDia = from.number("header_diameter");
    spec.exhaust = from.pipes("exhaust_sections");
    spec.crossAfter = from.integer("crossover_section");
    spec.crossMix = from.number("crossover_share");
    spec.steep = from.number("rasp");
    spec.exNoise = from.number("hiss");
    spec.crackle = from.number("crackle");
    spec.bare = from.number("open_headers");
    spec.airHz = from.number("air_damping_frequency");

    spec.runnerLen = from.number("runner_length");
    spec.plenum = from.number("plenum_volume");
    spec.ductLen = from.number("duct_length");

    spec.blown = static_cast<engine_sound::Blown>(from.integer("charger"));
    spec.boostBar = from.number("boost");
    spec.spool = from.number("turbo_size");
    spec.whistle = from.number("whistle");
    spec.bov = static_cast<engine_sound::Valve>(from.integer("relief_valve"));

    spec.exLevel = from.number("exhaust_level");
    spec.inLevel = from.number("intake_level");
    spec.mechLevel = from.number("mechanical_level");
    spec.gearWhine = from.number("gear_whine");
    spec.block = from.vector("block_resonances");
    spec.plain = from.flag("steady_hiss");

    spec.shiftTime = from.number("shift_time");
    spec.pedalTime = from.number("pedal_time");

    spec.propeller = from.flag("propeller");
    spec.propGear = from.number("propeller_ratio");
    spec.propBlades = from.integer("propeller_blades");
    spec.propLevel = from.number("propeller_level");
    spec.flap = from.flag("loose_flap");
    return spec;
}

// What would crash the model or make it divide by zero. Null when the engine can be built.
const char* problemWith(const EngineSpec& spec) {
    if (spec.cyl.empty()) return "firing_angles, cylinder_banks and header_lengths need at least one value each.";
    if (spec.exhaust.empty()) return "exhaust_sections needs at least one section.";
    if (!(spec.idle > 0) || !(spec.redline > spec.idle)) return "The idle speed must be above 0 and below the limiter.";
    const bool usable = spec.litres > 0 && spec.boreStroke > 0 && spec.compression > 1 && spec.rodRatio > 0.5
        && spec.inertia > 0 && spec.breath > 0 && spec.burnDur > 0 && spec.headerDia > 0 && spec.runnerLen > 0
        && spec.plenum > 0 && spec.ductLen > 0 && spec.airHz > 0 && spec.spool > 0 && spec.pedalTime > 0
        && spec.boostBar >= 0 && spec.shiftTime >= 0
        && spec.evc > spec.evo && spec.ivc > spec.ivo && spec.block[0] > 0 && spec.block[1] > 0 && spec.block[2] > 0;
    if (!usable) return "Sizes, times and ratios must be above 0, and valves must close after they open.";
    if (spec.blown == engine_sound::Blown::Roots && spec.boostBar <= 0) return "A supercharger needs boost.";
    if (spec.blown == engine_sound::Blown::Turbo && spec.boostBar <= 0) return "A turbo needs boost.";
    if (spec.kind == engine_sound::Kind::Rotary && spec.cyl.size() % 3 != 0) return "A rotary needs three firing_angles per rotor.";
    if (spec.kind == engine_sound::Kind::TwoStroke && (spec.evo >= 180 || spec.ivo >= 180)) return "Two-stroke ports must open before 180 degrees.";
    for (const auto& pipe : spec.exhaust)
        if (!(pipe.len > 0 && pipe.dia > 0 && pipe.lossHz > 0 && pipe.gain > 0 && pipe.gain <= 1)) return "An exhaust section has a size of 0, or passes on more than it gets.";
    int banks = 0, headers = 0;
    std::vector<bool> usedBank(spec.cyl.size(), false);
    for (const auto& cylinder : spec.cyl) {
        if (cylinder.headerLen <= 0) return "header_lengths must be above 0.";
        if (cylinder.bank < 0 || cylinder.bank >= static_cast<int>(spec.cyl.size())) return "cylinder_banks must count up from 0.";
        if (cylinder.header >= 0 && cylinder.header > headers) return "shared_headers must count up from 0 without gaps.";
        if (cylinder.header < 0 || cylinder.header == headers) ++headers;
        usedBank[static_cast<size_t>(cylinder.bank)] = true;
        banks = std::max(banks, cylinder.bank + 1);
    }
    for (int bank = 0; bank < banks; ++bank)
        if (!usedBank[static_cast<size_t>(bank)]) return "cylinder_banks must count up from 0 without gaps.";
    return nullptr;
}

// ---- shared by a stream and its playbacks --------------------------------------------------

struct Shared {
    std::atomic<bool>   running{false};
    std::atomic<double> rpm{0}, throttle{0}, roadSpeed{0}, topGearShare{1};
    std::atomic<int>    gear{1}, mic{0};

    VehicleState state() const {
        VehicleState now;
        now.running = running; now.rpm = rpm; now.throttle = throttle;
        now.gear = gear; now.roadSpeed = roadSpeed; now.topGearShare = topGearShare;
        return now;
    }
    // The lock is only ever held to copy or swap a pointer, so the audio thread hardly waits.
    std::shared_ptr<Voice> voice() { std::lock_guard<std::mutex> hold(lock); return current; }
    void replaceVoice(std::shared_ptr<Voice> next) { std::lock_guard<std::mutex> hold(lock); current.swap(next); }
private:
    std::mutex lock;
    std::shared_ptr<Voice> current;
};

// ---- classes ------------------------------------------------------------------------------

struct Names {
    StringName stream{"EngineSoundStream"}, playback{"EngineSoundPlayback"};
    StringName streamBase{"AudioStream"}, playbackBase{"AudioStreamPlaybackResampled"};
    StringName object{"Object"}, refCounted{"RefCounted"};
    StringName notification{"notification"}, unreference{"unreference"}, beginResample{"begin_resample"};
    StringName instantiatePlayback{"_instantiate_playback"}, isMonophonic{"_is_monophonic"};
    StringName start{"_start"}, stop{"_stop"}, isPlaying{"_is_playing"}, playbackPosition{"_get_playback_position"};
    StringName mixResampled{"_mix_resampled"}, samplingRate{"_get_stream_sampling_rate"};
};
Names* names = nullptr;

GDExtensionObjectPtr construct(StringName& base, StringName& name, GDExtensionClassInstancePtr instance, bool notify) {
    GDExtensionObjectPtr object = godot.constructObject(base.ptr());
    godot.setInstance(object, name.ptr(), instance);
    if (notify) {
        static const auto method = godot.getMethod(names->object.ptr(), names->notification.ptr(), HASH_NOTIFICATION);
        const int64_t what = NOTIFICATION_POSTINITIALIZE;
        const GDExtensionBool reversed = false;
        const GDExtensionConstTypePtr arguments[] = {&what, &reversed};
        godot.callMethod(method, object, arguments, nullptr);
    }
    return object;
}

// Rounds the tiny numbers of a fading sound to zero while it is worked out; they make CPUs crawl.
class FastFades {
public:
#ifdef HAS_SSE
    FastFades() : before(_mm_getcsr()) { _mm_setcsr(before | FLUSH_TO_ZERO); }
    ~FastFades() { _mm_setcsr(before); }
private:
    static constexpr unsigned FLUSH_TO_ZERO = 0x8040;
    unsigned before;
#endif
};

struct Playback {
    std::shared_ptr<Shared> shared;
    GDExtensionObjectPtr object = nullptr;
    std::atomic<bool> playing{false}, justStarted{false};
    int64_t framesPlayed = 0;

    static GDExtensionObjectPtr create(void*, GDExtensionBool notify) { return createFor(nullptr, notify); }
    static GDExtensionObjectPtr createFor(std::shared_ptr<Shared> from, bool notify) {
        auto* self = new Playback;
        self->shared = std::move(from);
        self->object = construct(names->playbackBase, names->playback, self, notify);
        return self->object;
    }
    static void free(void*, GDExtensionClassInstancePtr instance) { delete static_cast<Playback*>(instance); }

    static void start(GDExtensionClassInstancePtr instance, const GDExtensionConstTypePtr*, GDExtensionTypePtr) {
        auto* self = static_cast<Playback*>(instance);
        static const auto method = godot.getMethod(names->playbackBase.ptr(), names->beginResample.ptr(), HASH_BEGIN_RESAMPLE);
        self->framesPlayed = 0;
        self->justStarted = true;
        self->playing = true;
        godot.callMethod(method, self->object, nullptr, nullptr);
    }
    static void stop(GDExtensionClassInstancePtr instance, const GDExtensionConstTypePtr*, GDExtensionTypePtr) {
        static_cast<Playback*>(instance)->playing = false;
    }
    static void isPlaying(GDExtensionClassInstancePtr instance, const GDExtensionConstTypePtr*, GDExtensionTypePtr result) {
        *static_cast<GDExtensionBool*>(result) = static_cast<Playback*>(instance)->playing;
    }
    static void position(GDExtensionClassInstancePtr instance, const GDExtensionConstTypePtr*, GDExtensionTypePtr result) {
        *static_cast<double*>(result) = static_cast<double>(static_cast<Playback*>(instance)->framesPlayed) / engine_sound::RATE;
    }
    static void samplingRate(GDExtensionClassInstancePtr, const GDExtensionConstTypePtr*, GDExtensionTypePtr result) {
        *static_cast<double*>(result) = engine_sound::RATE;
    }
    // On the audio thread. An AudioFrame is two floats, left and right.
    static void mix(GDExtensionClassInstancePtr instance, const GDExtensionConstTypePtr* arguments, GDExtensionTypePtr result) {
        auto* self = static_cast<Playback*>(instance);
        float* out = *static_cast<float* const*>(arguments[0]);
        const int frames = static_cast<int>(*static_cast<const int64_t*>(arguments[1]));
        const std::shared_ptr<Voice> voice = self->shared ? self->shared->voice() : nullptr;
        if (voice && self->playing) {
            const FastFades fast;
            if (self->justStarted.exchange(false)) voice->listenAnew();
            voice->render(self->shared->state(), static_cast<Mic>(self->shared->mic.load()), out, frames);
        } else std::fill(out, out + 2 * frames, 0.0f);
        self->framesPlayed += frames;
        *static_cast<int64_t*>(result) = frames;
    }
    static GDExtensionClassCallVirtual getVirtual(void*, GDExtensionConstStringNamePtr name, uint32_t) {
        if (names->start.is(name)) return start;
        if (names->stop.is(name)) return stop;
        if (names->isPlaying.is(name)) return isPlaying;
        if (names->playbackPosition.is(name)) return position;
        if (names->samplingRate.is(name)) return samplingRate;
        if (names->mixResampled.is(name)) return mix;
        return nullptr;
    }
};

struct Stream {
    std::shared_ptr<Shared> shared = std::make_shared<Shared>();
    std::mutex specLock;
    EngineSpec spec;
    bool hasSpec = false;
    std::vector<double> lastRead;

    static GDExtensionObjectPtr create(void*, GDExtensionBool notify) {
        return construct(names->streamBase, names->stream, new Stream, notify);
    }
    static void free(void*, GDExtensionClassInstancePtr instance) { delete static_cast<Stream*>(instance); }

    static void instantiatePlayback(GDExtensionClassInstancePtr instance, const GDExtensionConstTypePtr*, GDExtensionTypePtr result) {
        GDExtensionObjectPtr playback = Playback::createFor(static_cast<Stream*>(instance)->shared, true);
        godot.setReference(result, playback);
        // The result holds its own reference now; give back the one from construction.
        static const auto method = godot.getMethod(names->refCounted.ptr(), names->unreference.ptr(), HASH_UNREFERENCE);
        GDExtensionBool isLast = false;
        godot.callMethod(method, playback, nullptr, &isLast);
    }
    static void isMonophonic(GDExtensionClassInstancePtr, const GDExtensionConstTypePtr*, GDExtensionTypePtr result) {
        *static_cast<GDExtensionBool*>(result) = true;
    }
    static GDExtensionClassCallVirtual getVirtual(void*, GDExtensionConstStringNamePtr name, uint32_t) {
        if (names->instantiatePlayback.is(name)) return instantiatePlayback;
        if (names->isMonophonic.is(name)) return isMonophonic;
        return nullptr;
    }

    // configure(settings: Resource, idle_rpm: float, limiter_rpm: float) -> bool
    // True when this is another engine than before and prepare() has work to do.
    static void configure(void*, GDExtensionClassInstancePtr instance, const GDExtensionConstTypePtr* arguments, GDExtensionTypePtr result) {
        auto* self = static_cast<Stream*>(instance);
        auto& changed = *static_cast<GDExtensionBool*>(result);
        changed = false;
        if (!arguments[0] || !*static_cast<void* const*>(arguments[0])) { reportError("There are no settings.", "configure"); return; }
        const double idleRpm = *static_cast<const double*>(arguments[1]), limiterRpm = *static_cast<const double*>(arguments[2]);
        SettingsReader reader(arguments[0]);
        const EngineSpec read = readSpec(reader, idleRpm, limiterRpm);
        reader.seen.push_back(idleRpm);
        reader.seen.push_back(limiterRpm);
        if (reader.seen == self->lastRead) return;
        self->lastRead = reader.seen;
        if (reader.missing) { reportError(reader.missing, "configure: the settings have no such property"); return; }
        if (const char* problem = problemWith(read)) { reportError(problem, "configure"); return; }
        std::lock_guard<std::mutex> hold(self->specLock);
        self->spec = read;
        self->hasSpec = true;
        changed = true;
    }
    // prepare(): builds the engine and sets its loudness. Takes about a tenth of a second, so
    // call it from a worker thread. The old engine keeps running until the new one is ready.
    static void prepare(void*, GDExtensionClassInstancePtr instance, const GDExtensionConstTypePtr*, GDExtensionTypePtr) {
        auto* self = static_cast<Stream*>(instance);
        EngineSpec next;
        {
            std::lock_guard<std::mutex> hold(self->specLock);
            if (!self->hasSpec) return;
            next = self->spec;
        }
        const FastFades fast;
        self->shared->replaceVoice(std::make_shared<Voice>(next));
    }
    // update(running: bool, rpm: float, throttle: float, gear: int, road_speed: float, top_gear_share: float)
    static void update(void*, GDExtensionClassInstancePtr instance, const GDExtensionConstTypePtr* arguments, GDExtensionTypePtr) {
        Shared& shared = *static_cast<Stream*>(instance)->shared;
        shared.running = *static_cast<const GDExtensionBool*>(arguments[0]) != 0;
        shared.rpm = *static_cast<const double*>(arguments[1]);
        shared.throttle = *static_cast<const double*>(arguments[2]);
        shared.gear = static_cast<int>(*static_cast<const int64_t*>(arguments[3]));
        shared.roadSpeed = *static_cast<const double*>(arguments[4]);
        shared.topGearShare = *static_cast<const double*>(arguments[5]);
    }
    // set_listening_position(position: int): 0 outside, 1 engine bay, 2 cabin
    static void setListeningPosition(void*, GDExtensionClassInstancePtr instance, const GDExtensionConstTypePtr* arguments, GDExtensionTypePtr) {
        const int64_t position = *static_cast<const int64_t*>(arguments[0]);
        static_cast<Stream*>(instance)->shared->mic = static_cast<int>(std::min<int64_t>(std::max<int64_t>(position, 0), 2));
    }
};

// ---- registration -------------------------------------------------------------------------

struct Argument { const char* name; GDExtensionVariantType type; };

struct Method {
    const char* name;
    GDExtensionClassMethodPtrCall call;
    std::vector<Argument> arguments;
    bool returnsBool;
};

const std::vector<Method>& streamMethods() {
    static const std::vector<Method> methods = {
        {"configure", Stream::configure, {{"settings", GDEXTENSION_VARIANT_TYPE_OBJECT},
            {"idle_rpm", GDEXTENSION_VARIANT_TYPE_FLOAT}, {"limiter_rpm", GDEXTENSION_VARIANT_TYPE_FLOAT}}, true},
        {"prepare", Stream::prepare, {}, false},
        {"update", Stream::update, {{"running", GDEXTENSION_VARIANT_TYPE_BOOL}, {"rpm", GDEXTENSION_VARIANT_TYPE_FLOAT},
            {"throttle", GDEXTENSION_VARIANT_TYPE_FLOAT}, {"gear", GDEXTENSION_VARIANT_TYPE_INT},
            {"road_speed", GDEXTENSION_VARIANT_TYPE_FLOAT}, {"top_gear_share", GDEXTENSION_VARIANT_TYPE_FLOAT}}, false},
        {"set_listening_position", Stream::setListeningPosition, {{"position", GDEXTENSION_VARIANT_TYPE_INT}}, false},
    };
    return methods;
}

// Calls that arrive with Variants, such as Object.call(): unwrap them and make the direct call.
void callWithVariants(void* userdata, GDExtensionClassInstancePtr instance, const GDExtensionConstVariantPtr* given,
                      GDExtensionInt count, GDExtensionVariantPtr result, GDExtensionCallError* error) {
    const Method& method = *static_cast<const Method*>(userdata);
    const size_t expected = method.arguments.size();
    if (static_cast<size_t>(count) != expected) {
        error->error = static_cast<size_t>(count) < expected ? GDEXTENSION_CALL_ERROR_TOO_FEW_ARGUMENTS : GDEXTENSION_CALL_ERROR_TOO_MANY_ARGUMENTS;
        error->expected = static_cast<int32_t>(expected);
        return;
    }
    constexpr size_t MAX_ARGUMENTS = 8;
    uint64_t values[MAX_ARGUMENTS] = {};                            // every type used here fits in 8 bytes
    GDExtensionConstTypePtr pointers[MAX_ARGUMENTS] = {};
    for (size_t i = 0; i < expected; ++i) {
        godot.fromVariantTo(method.arguments[i].type)(&values[i], const_cast<GDExtensionVariantPtr>(given[i]));
        pointers[i] = &values[i];
    }
    GDExtensionBool returned = false;
    method.call(nullptr, instance, pointers, &returned);
    if (method.returnsBool) godot.toVariantFrom(GDEXTENSION_VARIANT_TYPE_BOOL)(result, &returned);
    error->error = GDEXTENSION_CALL_OK;
}

void registerStreamMethod(const Method& method) {
    StringName methodName(method.name), noClass(""), resultName("");
    void* noHint = nullptr;
    godot.newString(&noHint, "");
    const auto describe = [&](GDExtensionVariantType type, StringName& name) {
        return GDExtensionPropertyInfo{type, name.ptr(), noClass.ptr(), 0, &noHint, PROPERTY_USAGE_DEFAULT};
    };
    std::vector<std::unique_ptr<StringName>> argumentNames;
    std::vector<GDExtensionPropertyInfo> infos;
    std::vector<GDExtensionClassMethodArgumentMetadata> metadata;
    for (const Argument& argument : method.arguments) {
        argumentNames.push_back(std::make_unique<StringName>(argument.name));
        infos.push_back(describe(argument.type, *argumentNames.back()));
        metadata.push_back(argument.type == GDEXTENSION_VARIANT_TYPE_FLOAT ? GDEXTENSION_METHOD_ARGUMENT_METADATA_REAL_IS_DOUBLE
                           : argument.type == GDEXTENSION_VARIANT_TYPE_INT ? GDEXTENSION_METHOD_ARGUMENT_METADATA_INT_IS_INT64
                                                                           : GDEXTENSION_METHOD_ARGUMENT_METADATA_NONE);
    }
    GDExtensionPropertyInfo returned = describe(GDEXTENSION_VARIANT_TYPE_BOOL, resultName);
    GDExtensionClassMethodInfo info{};
    info.name = methodName.ptr();
    info.method_userdata = const_cast<Method*>(&method);
    info.call_func = callWithVariants;
    info.ptrcall_func = method.call;
    info.method_flags = GDEXTENSION_METHOD_FLAGS_DEFAULT;
    info.has_return_value = method.returnsBool;
    info.return_value_info = &returned;
    info.argument_count = static_cast<uint32_t>(infos.size());
    info.arguments_info = infos.data();
    info.arguments_metadata = metadata.data();
    godot.registerMethod(library, names->stream.ptr(), &info);
    godot.destructorOf(GDEXTENSION_VARIANT_TYPE_STRING)(&noHint);
}

template <class Class>
void registerClass(StringName& name, StringName& base) {
    GDExtensionClassCreationInfo6 info{};
    info.is_exposed = true;
    info.create_instance_func = Class::create;
    info.free_instance_func = Class::free;
    info.get_virtual_func = Class::getVirtual;
    godot.registerClass(library, name.ptr(), base.ptr(), &info);
}

void initialize(void*, GDExtensionInitializationLevel level) {
    if (level != GDEXTENSION_INITIALIZATION_SCENE) return;
    names = new Names;
    registerClass<Playback>(names->playback, names->playbackBase);
    registerClass<Stream>(names->stream, names->streamBase);
    for (const Method& method : streamMethods()) registerStreamMethod(method);
}

void deinitialize(void*, GDExtensionInitializationLevel level) {
    if (level != GDEXTENSION_INITIALIZATION_SCENE) return;
    godot.unregisterClass(library, names->stream.ptr());
    godot.unregisterClass(library, names->playback.ptr());
    delete names;
    names = nullptr;
}

}  // namespace

EXPORTED GDExtensionBool engine_sound_init(GDExtensionInterfaceGetProcAddress getProcAddress, GDExtensionClassLibraryPtr classLibrary,
                                           GDExtensionInitialization* initialization) {
    library = classLibrary;
    if (!godot.load(getProcAddress)) return false;
    initialization->minimum_initialization_level = GDEXTENSION_INITIALIZATION_SCENE;
    initialization->initialize = initialize;
    initialization->deinitialize = deinitialize;
    return true;
}
