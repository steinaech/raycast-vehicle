@icon("res://addons/raycast_vehicle/icons/vehicle_settings.svg")
class_name VehicleSettings
extends Resource

## Everything that makes one vehicle: its body, axles and drive. The body's origin is on the
## ground under the standing vehicle and it faces -Z. Positions along the vehicle are metres
## ahead of that origin. The same simulation drives a city car and a truck; only this differs.

const FULL_SHARE := 1.0
const WHEELS_PER_AXLE := 2

@export_group("Body")
@export_range(10.0, 100000.0, 1.0, "suffix:kg") var mass := 1420.0
## 0.4 to 0.55 m for cars, 1 to 1.5 m for buses and trucks. Sets where a tall vehicle tips.
@export_range(0.0, 5.0, 0.005, "suffix:m") var center_of_mass_height := 0.45
## Metres ahead of the origin. Axles behind it count as the rear.
@export_range(-10.0, 10.0, 0.005, "suffix:m") var center_of_mass_position := 0.125
## Drag coefficient times frontal area. With the power, it sets the top speed.
@export_range(0.0, 20.0, 0.01, "suffix:m²") var drag_area := 0.64
## The drive pushes no further above this, forwards or in reverse. 0 is no limit.
@export_range(0.0, 500.0, 1.0, "suffix:km/h") var speed_limit_kmh := 0.0

@export_group("Steering")
## Diameter of the tightest circle.
@export_range(1.0, 60.0, 0.1, "suffix:m") var turning_circle := 10.4
## The line the vehicle turns around, metres ahead of the origin; usually the rear axle. Axles
## ahead of it steer, axles behind it counter-steer.
@export_range(-20.0, 20.0, 0.005, "suffix:m") var turn_center := -1.26

@export_group("Brakes")
## Per wheel at full brake, before the axle's share.
@export_range(0.0, 100000.0, 10.0, "suffix:N·m") var max_brake_torque := 4000.0
## Per wheel at full handbrake, before the axle's share.
@export_range(0.0, 100000.0, 10.0, "suffix:N·m") var max_handbrake_torque := 8000.0

@export_group("Parts")
## Front to back.
@export var axles: Array[VehicleAxleSettings] = []
## Empty for a trailer, a cart or a soapbox.
@export var drive: VehicleDriveSettings

@export_group("Ground")
## Physics layers the wheels stand on.
@export_flags_3d_physics var ground_mask := 1


## The settings a vehicle can change without touching the shared resource.
func own_copy() -> VehicleSettings:
	return duplicate_deep(Resource.DEEP_DUPLICATE_ALL)


## Every tire on the vehicle, once each: axles often share one.
func tires() -> Array[VehicleTireSettings]:
	var found: Array[VehicleTireSettings] = []
	for axle in axles:
		if axle.tire and not found.has(axle.tire):
			found.append(axle.tire)
	return found


func min_turn_radius() -> float:
	return turning_circle * 0.5


## Puts every suspension mount where the standing vehicle has its wheel centres one radius
## above the origin, so a model built standing on the ground also stands there in game.
func fit_mount_heights(gravity: float) -> void:
	for index in axles.size():
		var axle := axles[index]
		var wheel_load := mass * gravity * axle_load_share(index) / WHEELS_PER_AXLE
		axle.mount_height = axle.wheel_radius + axle.suspension_travel - wheel_load / axle.spring_rate


## Share of the standing weight on an axle: from the centre of mass with two axles, even with
## any other number.
func axle_load_share(index: int) -> float:
	if axles.size() != 2:
		return FULL_SHARE / axles.size()
	var other := axles[1 - index]
	return (center_of_mass_position - other.position) / (axles[index].position - other.position)


## Lateral acceleration in g at which the standing vehicle would tip, from its narrowest axle.
func rollover_threshold() -> float:
	var narrowest := INF
	for axle in axles:
		narrowest = minf(narrowest, axle.track_width)
	return narrowest / (2.0 * maxf(center_of_mass_height, 0.01))


## Peak side grip of the weakest axle's tire on dry asphalt, in g.
func weakest_lateral_grip() -> float:
	var weakest := INF
	for axle in axles:
		weakest = minf(weakest, VehicleTireSettings.peak_of(axle.tire.lateral).y * axle.tire.grip)
	return weakest
