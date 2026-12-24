class_name VehicleDrive
extends RefCounted

## Base for the running side of a drive. The vehicle calls simulate() once per step, after the
## wheel contacts and before the tire forces, so it sees the wheel speeds of the last step.

const REVERSE_GEAR := -1

## Readouts.
var gear := 1
var rpm := 0.0
## 0 to 1, how far the engine or motor is opened, in either direction.
var throttle := 0.0


## Total torque at the driven wheels, N·m. Negative drives backwards.
func simulate(_vehicle: RaycastVehicle, _delta: float) -> float:
	return 0.0


## The most torque at the driven wheels right now, N·m, with the throttle fully open.
func available_torque(_vehicle: RaycastVehicle) -> float:
	return 0.0


## The vehicle was put on the road already moving: pick a gear for its speed.
func match_speed() -> void:
	pass


## kg·m² the driven wheels feel together in the current gear.
func driveline_inertia() -> float:
	return 0.0


## Takes new settings while running. False when they are for another kind of drive.
func accept(_settings: VehicleDriveSettings) -> bool:
	return false


func reset_to_standstill() -> void:
	gear = 1
	rpm = 0.0
	throttle = 0.0
