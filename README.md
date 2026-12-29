# Raycast Vehicle: cars, vans and trucks for Godot 4

A complete vehicle on raycast wheels: springs and anti-roll bars, tires that grip, slide and
spin, an engine with an automatic gearbox or an electric motor, and driving assists that keep a
powerful car catchable on a keyboard. The engine you hear is simulated too, stroke by stroke,
with no samples.

All GDScript, except the optional engine sound: a small C++ library, built for 64-bit Windows.

The same code drives a city car and a truck; the numbers in a `VehicleSettings` resource make
the difference.

## Install

The repository is the addon folder itself, and must live at `res://addons/raycast_vehicle/`.
Add it to a project as a git submodule
(`git submodule add https://github.com/steinaech/raycast-vehicle.git addons/raycast_vehicle`),
or clone or copy it there.
Requires Godot 4.8 or later, with Jolt or Godot Physics. Nothing needs enabling: the node and
resource types register themselves. (The plugin entry only lists the addon.)

Open `demo/demo.tscn` and run it (F6): arrow keys drive, the action `ui_select` (space) is the
handbrake. There is a patch of ice and a ramp.

## Quick start

1. Add a **RaycastVehicle**. Its origin is on the ground under the standing car, and it faces −Z.
2. Give it a **CollisionShape3D** for the body, kept clear of the ground. The physics engine
   takes the car's inertia from it.
3. Set **Settings** to `presets/vehicles/sports_coupe.tres`, or make your own `VehicleSettings`.
4. Add a **VehicleDriverInput** *above* the vehicle in the tree, point it at the vehicle and
   name your input actions.
5. Add a **VehicleWheelVisuals** and list the wheel models: front left, front right, then the
   next axle back. Each needs its origin at the wheel's centre.

6. Optional: add a **VehicleRolloverGuard** below the vehicle and point it at the vehicle.
7. Optional: add a **VehicleEngineSound** below the vehicle and point it at the vehicle.

Mass, centre of mass, damping and the wheels come from the settings, so leave those properties
of the rigid body alone.

## Drive it from code

Write the inputs in every physics tick, from a node above the vehicle:

| Property | Range | Meaning |
| --- | --- | --- |
| `throttle_input` | −1 to 1 | Negative drives backwards, once the car has nearly stopped |
| `brake_input` | 0 to 1 | |
| `handbrake_input` | 0 to 1 | |
| `steer_input` | −1 to 1 | 1 is full right. The curvature of the turn, not a wheel angle |
| `burnout_input` | 0 to 1 | Frees the driven wheels from brake and handbrake, which hold the others |
| `shift_urgency` | 0 to 1 | 1 shifts at the data sheet's revs, 0 early, like a driver in no hurry |

Useful while playing:

- `apply_settings(settings)` changes parts on a moving car; speed, gear and wheel spin carry on.
- `teleport(pose)` moves it and stops it.
- `guide(pose, speed, acceleration, delta)`, called every physics step, moves it along a path
  instead of on its tires, which is cheap enough for heavy traffic. Set `steer_input`,
  `throttle_input` and `brake_input` yourself, as on its tires: they don't move the vehicle, but
  its front wheels, engine and sound follow them. (Before 0.5.0 it worked them out from the
  motion.) `is_guided` tells.
- `release(velocity)` puts a guided vehicle back on its tires, for instance after a hit.
- `current_velocity()` is right whichever moves it.
- `drive_torque_scale` and `tire_grip_scale` are multipliers for damage or power-ups.
- `drive_enabled = false` stops the engine; brakes and steering still work.
- The signal `settings_applied` fires after every `apply_settings()`.
- The signal `guided_changed(guided)` fires when `guide()` takes over and when `release()` hands
  back. Switch off effects that only make sense on tires there.
- Physics interpolation is supported; the wheel visuals follow the smoothed body.

Read for HUD, sound and effects: `speed_forward`, `travel_speed`, `gear()`, `rpm()`,
`drive.throttle`, `slide.slide_angle`, and for each of `wheels`: `is_grounded`, `contact_point`, `contact_normal`,
`suspension_force`, `slip_ratio`, `slip_angle` (degrees), `is_spinning`, `is_locked`,
`shown_slip_speed()` and `surface_id`.

## Settings

| Resource | Holds |
| --- | --- |
| `VehicleSettings` | Mass, centre of mass, air drag, speed limit, turning circle, brake torque, the axles and the drive |
| `VehicleAxleSettings` | Position, track, wheels, springs, anti-roll bar, shares of drive and brakes, limited slip |
| `VehicleTireSettings` | Grip curves, a grip multiplier and extra grip for braking (arcade brakes) |
| `CombustionDriveSettings` | Torque curve, rev range, engine braking, gear ratios, shift points and the engine's sound |
| `EngineSoundSettings` | What the engine is built of, for its sound only |
| `ElectricDriveSettings` | Torque, power, reduction |
| `VehicleAssistSettings` | Steering, traction, drift and brakes, each from 0 (off) to 1 |

`presets/tires/` has six tires from truck to semi-slick. Positions along the car are metres
ahead of its origin.

A new vehicle is easiest from the ground up:

1. **Body.** Real mass. Centre of mass 0.4 to 0.55 m high for cars, 1 to 1.5 m for trucks.
2. **Axles.** Real wheelbase, track and wheel radius. Set the turn centre to the rear axle.
3. **Springs.** Weight on the wheel divided by how far it should sink. Damper: a tenth to a
   twentieth of the spring rate. `fit_mount_heights()` then makes a model stand as it was built.
4. **Tires.** Pick a grip.
5. **Drive.** Real torque, rev range and ratios.
6. **Brakes.** Enough torque that the tires, not the brakes, set the limit. Real tires stop at
   about 1 g; for harder, arcade braking raise the tires' `braking_grip` and the torque with it.
7. **Assists last.** Judge the car with them off first.

A vehicle taller than its tires can hold (track ÷ twice the height of the centre of mass below
the tire's grip) tips before it slides. The steering assist finds this by itself and keeps the
turn under that point. A kerb or a crash can still roll any vehicle.

## Rollover guard

`VehicleRolloverGuard` is for games where that must not happen. It keeps the vehicle within
`max_tilt` (25°) of the ground under its wheels, whatever turns or hits it. Further inside that
angle it does nothing, so body lean and handling stay as they are. After `release_delay` in the
air off a ramp the vehicle is let go and can land on its roof; one knocked into the air is not
let go. Leave the node out for a pure simulation.

`VehicleTiltLimit.hold()` does the same for any other `RigidBody3D`, such as a wreck.

## Engine sound

`VehicleEngineSound` is an `AudioStreamPlayer3D` that plays the engine described by **Sound** in
the vehicle's `CombustionDriveSettings`. Every firing stroke, exhaust pipe, muffler and turbo is
worked out live. It follows the vehicle's rpm, throttle and gears and never changes how the
vehicle drives. `drive_enabled = false` lets the engine die; true cranks it back to life.

Fill in an `EngineSoundSettings` with a real engine's displacement, bore and stroke,
compression and firing order. `presets/engine_sounds/straight_six.tres`, on the sports coupe, is
an example. Idle speed and limiter come from the drive settings.

- **What to change first:** `firing_angles` and `cylinder_banks` make the character, the
  `exhaust_sections` the tone (a short, wide, damped section is a muffler), `crackle` the pops
  after lifting off. `shift_time` 0 is an automatic that keeps pulling through a shift.
- `listening_position` moves the microphone outside, into the engine bay or into the cabin.
- Edits show after `apply_settings()`. The new engine is built on a worker thread in about a
  tenth of a second while the old one plays on.
- Give one to every vehicle. An engine takes 4 to 15% of a CPU core, so only the nearest to the
  listener sound at once: `VehicleEngineSound.max_sounding` (6) of them, and none beyond the
  node's `max_distance`, if set.
- To build the library for another platform, see [native/README.md](native/README.md).

## Surfaces

Without a surface provider all ground is dry asphalt. `GroupSurfaceProvider` picks a
`VehicleSurface` from the collider's groups. For terrain textures or weather, extend
`VehicleSurfaceProvider` and set `surface_id`, `surface_grip` and
`surface_rolling_resistance` on the wheel in `apply_to()`.

## Structure

- `src/raycast_vehicle.gd` runs the step in order: input, motion, slide state, steering, wheel
  contacts, handbrake limit, drive, assists, axles, air drag.
- `src/simulation/` has the wheel, the axle (differential and traction control), the steering
  limit, the slide state (drift assist) and the drives.
- `src/settings/` and `src/surfaces/` are data. `src/components/` are the optional nodes.
- `native/` is the source of the engine sound library in `bin/`.

To add another kind of drive, extend `VehicleDriveSettings` and `VehicleDrive`.

## Physics rate

Runs at any fixed rate. A rolling wheel restarts at road speed in every step and carries the
step's torque as a small speed difference, which the tire reads as slip. That difference is
taken over a fixed 0.02 s (`RaycastWheel.ROLLING_TORQUE_TIME`), so the tires feel the same at
50, 60 or 120 ticks per second.

## Limits

- One ray per wheel sees one point, so a sharp kerb lifts the wheel at once.
- Wheels have no collision of their own; the body's shape does the bumping.
- No manual gearbox, no tire temperature or wear.
- Engine sound on 64-bit Windows only until the library is built for other platforms. No tire or
  wind noise, and electric motors are silent.

## Credit

The engine sound is [Firing Order](https://github.com/Meenic/firing-order) by **Meenic**
(Copyright (c) 2026 Meenic, MIT): the whole engine model is Meenic's work. We made it follow a
vehicle and play in Godot. The original has 21 more engines to look at for ideas.
Its licence is in [native/LICENSE-firing-order.txt](native/LICENSE-firing-order.txt).
`native/gdextension_interface.h` is part of [Godot Engine](https://godotengine.org) (MIT).

The vehicle model follows
[Vehicle Fundamentals](https://vehicle-fundamentals.prototypeeverything.com/) by Prototype
Everything, whose formulas and snippets are MIT-0. This is an independent Godot implementation
and is not affiliated with it. MIT licensed; see [LICENSE.txt](LICENSE.txt).
