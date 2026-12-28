class_name VehicleGuide
extends RefCounted

## Works a vehicle that is moved along a path (RaycastVehicle.guide): finds the gear and the revs
## that go with its speed and pedals, and turns and rolls the wheels. So sound and wheels need not
## know whether tires or a path move the vehicle.

## The engine, gearbox and wheels need no more than this, which keeps heavy traffic cheap.
const REFRESH_TIME := 1.0 / 20.0
## Vehicles take turns refreshing, in this many groups.
const REFRESH_GROUPS := 6

static var _next_group := 0

var _time := 0.0


func start(vehicle: RaycastVehicle) -> void:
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
	for axle in vehicle.axles:
		axle.steer(vehicle.steer_input, vehicle.settings.min_turn_radius(), vehicle.settings.turn_center)
		axle.left.roll_along(vehicle.speed_forward)
		axle.right.roll_along(vehicle.speed_forward)
	if vehicle.drive and vehicle.drive_enabled:
		vehicle.drive.simulate(vehicle, delta)
