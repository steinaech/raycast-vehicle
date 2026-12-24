# Engine sound library

`EngineSoundStream`, the audio stream behind the `VehicleEngineSound` node. It works out the
gas pressure in every cylinder and pipe 96,000 times a second, which is too much for GDScript,
so this one part of the add-on is C++.

| File | What it is |
| --- | --- |
| `engine_model.h` | The engine model, adapted from Firing Order. The top of the file lists what changed. |
| `engine_sound_extension.cpp` | Gives the model to Godot: reads `EngineSoundSettings`, plays the sound. |
| `gdextension_interface.h` | Godot's own C interface, written out by Godot 4.8 (MIT). |
| `LICENSE-firing-order.txt` | The licence of the original. |

## Credit

The engine model is [Firing Order](https://github.com/Meenic/firing-order) by **Meenic**,
Copyright (c) 2026 Meenic, MIT License (version 1.1.1, commit `eb07594`). The simulation of gas,
combustion, pipes, valve train, turbo and microphones is Meenic's work. Keep the notice and the
licence file with any copy, including the built library.

## Build

There is a built library for 64-bit Windows in `bin/`. Without one for the platform, the add-on
works as before and `VehicleEngineSound` stays silent with a warning.

Building needs a C++17 compiler and nothing else: no godot-cpp, no SCons.

**Windows:** run `build_windows.bat` (Visual Studio or its Build Tools, with the C++ tools). Stop
a running game first, and restart the editor afterwards.

**Linux and macOS** (not tried yet), from this folder:

```sh
# Linux
g++ -std=c++17 -O2 -fPIC -shared -fvisibility=hidden engine_sound_extension.cpp -o ../bin/libengine_sound.linux.x86_64.so
# macOS, Intel and Apple silicon in one file
clang++ -std=c++17 -O2 -fPIC -shared -fvisibility=hidden -arch x86_64 -arch arm64 engine_sound_extension.cpp -o ../bin/libengine_sound.macos.dylib
```

Then add the file under `[libraries]` in `engine_sound.gdextension`:

```ini
linux.x86_64 = "res://addons/raycast_vehicle/bin/libengine_sound.linux.x86_64.so"
macos = "res://addons/raycast_vehicle/bin/libengine_sound.macos.dylib"
```

It is written for the normal, single precision builds of Godot.

## Take over a newer Firing Order

`engine_model.h` keeps the original's order and names so the two can be compared. Compare the
original at `eb07594` with the new version, and carry the changes over by hand. What drives the
crank (`follow`, `gearbox`, `followVehicle`, `stepCrank`) and `Voice` are ours.
