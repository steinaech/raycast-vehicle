@icon("res://addons/raycast_vehicle/icons/raycast_vehicle.svg")
class_name VehicleRolloverGuard
extends Node

## Keeps a RaycastVehicle on its wheels: turning, kerbs and collisions cannot tip it past
## max_tilt. A vehicle that drives off a ramp is let go in the air and may land badly; one
## that was knocked into the air is not. Optional, and it leaves normal body lean alone.
##
## Put it below the vehicle in the tree, so it acts after the vehicle's own step.

enum State { HOLDING, RELEASED }

## Ground steeper than this is a wall or an edge, not something to stand upright on.
const MAX_GROUND_SLOPE := deg_to_rad(50.0)
## Seconds the ground direction takes to follow a change, so an edge under one wheel does not
## jerk the vehicle.
const GROUND_FOLLOW_TIME := 0.1

@export var vehicle: RaycastVehicle
## Furthest the vehicle may lean from the ground it stands on.
@export_range(10.0, 60.0, 1.0, "radians_as_degrees") var max_tilt := deg_to_rad(25.0)
## Time in the air before a vehicle that jumped is let go.
@export_range(0.0, 2.0, 0.05, "suffix:s") var release_delay := 0.3
## For this long on its wheels after a hit, a vehicle that leaves the ground still counts as
## knocked into the air.
@export_range(0.0, 2.0, 0.05, "suffix:s") var hit_memory := 0.5

var state := State.HOLDING

var _ground_up := Vector3.UP
var _air_time := 0.0
## Runs down only on the ground, so a hit is remembered for the whole flight after it.
var _hit_time_left := 0.0


func _ready() -> void:
	if vehicle:
		# Without a contact to report, the engine does not count them. The wheels are rays, so
		# any contact is the bodywork touching something.
		vehicle.max_contacts_reported = maxi(vehicle.max_contacts_reported, 1)
		vehicle.guided_changed.connect(_on_guided_changed)
		_on_guided_changed(vehicle.is_guided)


func _on_guided_changed(guided: bool) -> void:
	set_physics_process(not guided)


func _physics_process(delta: float) -> void:
	if not vehicle or vehicle.freeze:
		return
	_follow_ground(delta)
	_remember_hits(delta)
	_update_state(delta)
	if state == State.HOLDING:
		VehicleTiltLimit.hold(vehicle, _ground_up, max_tilt)


## The average direction of the ground under the wheels; straight up in the air.
func _follow_ground(delta: float) -> void:
	var world_up := _world_up()
	var target := Vector3.ZERO
	for wheel in vehicle.wheels:
		if wheel.is_grounded and wheel.contact_normal.angle_to(world_up) < MAX_GROUND_SLOPE:
			target += wheel.contact_normal
	if target.is_zero_approx():
		target = world_up
	_ground_up = _ground_up.lerp(target.normalized(), minf(delta / GROUND_FOLLOW_TIME, 1.0)).normalized()


func _remember_hits(delta: float) -> void:
	if _is_touching_something():
		_hit_time_left = hit_memory
	elif vehicle.grounded_wheel_count() > 0:
		_hit_time_left = maxf(_hit_time_left - delta, 0.0)


func _update_state(delta: float) -> void:
	var is_on_wheels := vehicle.grounded_wheel_count() > 0
	_air_time = 0.0 if is_on_wheels else _air_time + delta
	match state:
		State.HOLDING:
			if _air_time > release_delay and is_zero_approx(_hit_time_left):
				state = State.RELEASED
		State.RELEASED:
			if is_on_wheels and vehicle.global_basis.y.angle_to(_ground_up) < max_tilt:
				state = State.HOLDING


func _is_touching_something() -> bool:
	var body_state := PhysicsServer3D.body_get_direct_state(vehicle.get_rid())
	return body_state != null and body_state.get_contact_count() > 0


func _world_up() -> Vector3:
	var gravity := vehicle.get_gravity()
	return Vector3.UP if gravity.is_zero_approx() else -gravity.normalized()
