# Raycast Vehicle: cars, vans and trucks for Godot 4

A complete vehicle on raycast wheels: springs and anti-roll bars, tires that grip, slide and
spin, an engine with an automatic gearbox or an electric motor, and driving assists that keep a
powerful car catchable on a keyboard. Pure GDScript, no external tools.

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
| `burnout_input` | 0 to 1 | Frees the driven wheels and holds the others with the brake |

Useful while playing:

- `apply_settings(settings)` changes parts on a moving car; speed, gear and wheel spin carry on.
- `teleport(pose)` moves it and stops it.
- `drive_torque_scale` and `tire_grip_scale` are multipliers for damage or power-ups.
- `drive_enabled = false` stops the engine; brakes and steering still work.

Read for HUD, sound and effects: `speed_forward`, `travel_speed`, `gear()`, `rpm()`,
`slide.slide_angle`, and for each of `wheels`: `is_grounded`, `contact_point`, `contact_normal`,
`suspension_force`, `slip_ratio`, `slip_angle` (degrees), `is_spinning`, `is_locked`,
`shown_slip_speed()` and `surface_id`.

## Settings

| Resource | Holds |
| --- | --- |
| `VehicleSettings` | Mass, centre of mass, air drag, speed limit, turning circle, brake torque, the axles and the drive |
| `VehicleAxleSettings` | Position, track, wheels, springs, anti-roll bar, shares of drive and brakes, limited slip |
| `VehicleTireSettings` | Grip curves, a grip multiplier and extra grip for braking (arcade brakes) |
| `CombustionDriveSettings` | Torque curve, rev range, engine braking, gear ratios and shift points |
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

## Credit

The vehicle model follows
[Vehicle Fundamentals](https://vehicle-fundamentals.prototypeeverything.com/) by Prototype
Everything, whose formulas and snippets are MIT-0. This is an independent Godot implementation
and is not affiliated with it. MIT licensed; see [LICENSE.txt](LICENSE.txt).
