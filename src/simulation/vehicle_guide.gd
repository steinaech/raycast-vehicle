class_name VehicleGuide
extends RefCounted

## Works a vehicle that is moved along a path (RaycastVehicle.guide): finds the pedals, the
## steering, the gear and the revs that go with the motion, and rolls the wheels. So lights,
## sound and wheels need not know whether tires or a path move the vehicle.

## The pedals and the gearbox need no more than this, which keeps heavy traffic cheap.
const REFRESH_TIME := 1.0 / 20.0
## Vehicles take turns refreshing, in this many groups.
const REFRESH_GROUPS := 6
## Slowing down by less than this, m/s², needs no brake, only a lifted throttle.
const COAST_DECELERATION := 1.0
## Below this speed, m/s, the brake holds the vehicle until it pulls away at least this hard.
const STANDING_SPEED := 0.3
const PULL_AWAY_ACCELERATION := 0.5
## Slower than this the path says too little about the steering.
const MIN_STEER_SPEED := 1.0

static var _next_group := 0

var _time := 0.0
var _heading := Vector3.FORWARD


func start(vehicle: RaycastVehicle) -> void:
	_heading = -vehicle.global_basis.z
	if vehicle.drive:
		vehicle.drive.match_speed()
	_refresh(vehicle, REFRESH_TIME)
	_time = REFRESH_TIME * _next_group / REFRESH_GROUPS
	_next_group = (_next_group + 1) % REFRESH_GROUPS


## Every physics step, after the vehicle has its new place and speed.
func follow(vehicle: RaycastVehicle, delta: float) -> void:
	_time += delta
	if _time < REFRESH_TIME:
		return
	_refresh(vehicle, _time)
	_time = 0.0


func _refresh(vehicle: RaycastVehicle, delta: float) -> void:
	_find_steering(vehicle, delta)
	_find_pedals(vehicle)
	for axle in vehicle.axles:
		axle.steer(vehicle.steer_input, vehicle.settings.min_turn_radius(), vehicle.settings.turn_center)
		axle.left.roll_along(vehicle.speed_forward)
		axle.right.roll_along(vehicle.speed_forward)
	if vehicle.drive and vehicle.drive_enabled:
		vehicle.drive.simulate(vehicle, delta)


func _find_steering(vehicle: RaycastVehicle, delta: float) -> void:
	var heading := -vehicle.global_basis.z
	var turned_left := _heading.signed_angle_to(heading, Vector3.UP)
	_heading = heading
	if vehicle.speed_forward > MIN_STEER_SPEED:
		var curvature := turned_left / (delta * vehicle.speed_forward)
		vehicle.steer_input = clampf(-curvature * vehicle.settings.min_turn_radius(), -1.0, 1.0)


func _find_pedals(vehicle: RaycastVehicle) -> void:
	vehicle.throttle_input = 0.0
	vehicle.brake_input = 0.0
	if vehicle.speed_forward < STANDING_SPEED and vehicle.acceleration_forward < PULL_AWAY_ACCELERATION:
		vehicle.brake_input = 1.0
		return
	var drag := 0.5 * RaycastVehicle.AIR_DENSITY * vehicle.settings.drag_area * vehicle.speed_forward * vehicle.speed_forward
	var torque := (vehicle.mass * vehicle.acceleration_forward + drag) * vehicle.wheels[0].radius
	if vehicle.acceleration_forward < -COAST_DECELERATION:
		vehicle.brake_input = clampf(-torque / maxf(_full_brake_torque(vehicle), 1.0), 0.0, 1.0)
	elif vehicle.drive:
		vehicle.throttle_input = clampf(torque / maxf(vehicle.drive.available_torque(vehicle), 1.0), 0.0, 1.0)


func _full_brake_torque(vehicle: RaycastVehicle) -> float:
	var total := 0.0
	for axle in vehicle.axles:
		total += VehicleAxle.WHEELS * vehicle.settings.max_brake_torque * axle.settings.brake_share
	return total
