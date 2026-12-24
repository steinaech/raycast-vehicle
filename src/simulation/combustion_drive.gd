class_name CombustionDrive
extends VehicleDrive

## An engine, an automatic clutch and an automatic gearbox. The engine turns with the driven
## wheels; the gearbox shifts by road speed, so wheelspin does not fool it.

const DIRECTION_CHANGE_SPEED := 1.0
## Seconds between two shifts, so the gearbox cannot hunt.
const SHIFT_DELAY := 0.4
## The limiter takes the torque back over this many rpm.
const LIMITER_BAND := 250.0
## A driver in no hurry shifts at this share of the data sheet's shift points.
const RELAXED_SHIFT_SHARE := 0.42
## Moving off, the clutch slips from this share of the rev range ...
const LAUNCH_REV_SHARE := 0.3
## ... and has stopped slipping when the wheels turn the engine at this many times those revs.
const LAUNCH_END_FACTOR := 2.0
## Throttle at which the clutch is fully closed.
const CLUTCH_CLOSED_THROTTLE := 0.25
## Times idle: off the throttle the clutch stays closed above this.
const CLUTCH_RELEASE_FACTOR := 1.25
## Share of max rpm at which engine braking reaches its full torque.
const FULL_ENGINE_BRAKE_SHARE := 0.9
## rpm per second: per N·m against a slipping clutch, towards gearbox speed under throttle,
## coasting, and back to idle.
const REV_UP_RATE := 11.0
const CLUTCH_PULL_RATE := 900.0
const COAST_RATE := 2600.0
const IDLE_RETURN_RATE := 1800.0

var settings: CombustionDriveSettings

var _shift_timer := 0.0
var _is_at_limiter := false
## Set when the parts change on a moving car: pick a gear for the speed.
var _picks_gear := false


func _init(drive_settings: CombustionDriveSettings) -> void:
	settings = drive_settings
	rpm = settings.idle_rpm


func accept(new_settings: VehicleDriveSettings) -> bool:
	if new_settings is not CombustionDriveSettings:
		return false
	settings = new_settings
	gear = mini(gear, settings.gear_ratios.size())
	match_speed()
	return true


func match_speed() -> void:
	_picks_gear = true


func reset_to_standstill() -> void:
	gear = 1
	rpm = settings.idle_rpm
	throttle = 0.0
	_shift_timer = 0.0
	_is_at_limiter = false


func available_torque(vehicle: RaycastVehicle) -> float:
	return _full_throttle_torque(vehicle) * absf(_total_ratio())


func driveline_inertia() -> float:
	var ratio := _total_ratio()
	return settings.inertia * ratio * ratio


func simulate(vehicle: RaycastVehicle, delta: float) -> float:
	_select_direction(vehicle)
	if vehicle.has_driven_ground_contact():
		_pick_gear_after_change(vehicle)
		_shift(vehicle, delta)
	var ratio := _total_ratio()
	throttle = clampf(vehicle.throttle_input * signf(ratio), 0.0, 1.0)
	return (_engine_torque(vehicle, ratio, delta) - _engine_brake(vehicle, ratio)) * ratio


## At the crankshaft, at the engine's present speed.
func _full_throttle_torque(vehicle: RaycastVehicle) -> float:
	return settings.torque_curve.sample(inverse_lerp(settings.idle_rpm, settings.max_rpm, rpm)) \
		* settings.max_torque * vehicle.drive_torque_scale


func _shift_up_rpm(vehicle: RaycastVehicle) -> float:
	return minf(settings.shift_up_rpm, settings.max_rpm) * _shift_share(vehicle)


func _shift_share(vehicle: RaycastVehicle) -> float:
	return lerpf(RELAXED_SHIFT_SHARE, 1.0, vehicle.shift_urgency)


## Gear times final drive, negative in reverse.
func _total_ratio() -> float:
	var ratio := -settings.reverse_ratio if gear < 0 else settings.gear_ratios[gear - 1]
	return ratio * settings.final_drive_ratio


func _select_direction(vehicle: RaycastVehicle) -> void:
	if vehicle.throttle_input < 0.0 and gear > 0 and vehicle.travel_speed < DIRECTION_CHANGE_SPEED:
		gear = REVERSE_GEAR
	elif vehicle.throttle_input > 0.0 and gear < 0 and vehicle.travel_speed > -DIRECTION_CHANGE_SPEED:
		gear = 1


func _pick_gear_after_change(vehicle: RaycastVehicle) -> void:
	if not _picks_gear:
		return
	_picks_gear = false
	if gear < 0:
		return
	var wheel_rpm := absf(vehicle.driven_rolling_speed()) * VehicleMath.RAD_PER_SEC_TO_RPM
	gear = 1
	while gear < settings.gear_ratios.size() and wheel_rpm * _total_ratio() > _shift_up_rpm(vehicle):
		gear += 1


func _shift(vehicle: RaycastVehicle, delta: float) -> void:
	_shift_timer -= delta
	if _shift_timer > 0.0 or gear < 0:
		return
	var road_rpm := absf(vehicle.driven_rolling_speed() * _total_ratio()) * VehicleMath.RAD_PER_SEC_TO_RPM
	# Slipping wheels reach the limiter before the road reaches the shift point. Shift there
	# too, unless the driver asked for a slide.
	var is_held_by_limiter := _is_at_limiter and vehicle.slide.drift_intent <= 0.0 \
		and road_rpm * (1.0 + vehicle.driven_peak_slip()) > settings.max_rpm - LIMITER_BAND
	if gear < settings.gear_ratios.size() and (road_rpm > _shift_up_rpm(vehicle) or is_held_by_limiter):
		gear += 1
		_shift_timer = SHIFT_DELAY
	elif road_rpm < settings.shift_down_rpm * _shift_share(vehicle) and gear > 1:
		gear -= 1
		_shift_timer = SHIFT_DELAY


## Torque through the clutch at the crankshaft, and the engine's new rpm.
func _engine_torque(vehicle: RaycastVehicle, ratio: float, delta: float) -> float:
	rpm = clampf(rpm, settings.idle_rpm, settings.max_rpm)
	_is_at_limiter = false
	var torque := _full_throttle_torque(vehicle) * throttle
	var clutch := clampf(throttle / CLUTCH_CLOSED_THROTTLE, 0.0, 1.0)
	var gearbox_rpm := absf(vehicle.driven_wheel_speed() * ratio) * VehicleMath.RAD_PER_SEC_TO_RPM
	if clutch >= 1.0:
		# Closed: slips when moving off, then turns with the driven wheels.
		var wheel_rpm := absf(vehicle.driven_turning_speed() * ratio) * VehicleMath.RAD_PER_SEC_TO_RPM
		rpm = _closed_clutch_rpm(wheel_rpm)
		_is_at_limiter = wheel_rpm > settings.max_rpm - LIMITER_BAND
		if _is_at_limiter:
			torque *= VehicleMath.share_between(settings.max_rpm, settings.max_rpm - LIMITER_BAND, wheel_rpm)
	elif throttle > 0.0:
		rpm += torque * REV_UP_RATE * delta
		rpm = move_toward(rpm, maxf(gearbox_rpm, settings.idle_rpm), clutch * CLUTCH_PULL_RATE * delta)
	elif gearbox_rpm > settings.idle_rpm * CLUTCH_RELEASE_FACTOR:
		rpm = move_toward(rpm, gearbox_rpm, COAST_RATE * delta)
	else:
		rpm = move_toward(rpm, settings.idle_rpm, IDLE_RETURN_RATE * delta)
	rpm = clampf(rpm, settings.idle_rpm, settings.max_rpm)
	return torque * clutch


## Against the way the engine turns, so it also slows a car rolling backwards in a forward gear.
func _engine_brake(vehicle: RaycastVehicle, ratio: float) -> float:
	var gearbox_rpm := vehicle.driven_wheel_speed() * ratio * VehicleMath.RAD_PER_SEC_TO_RPM
	return settings.engine_brake_torque * signf(gearbox_rpm) * VehicleMath.share_between(
		settings.idle_rpm * CLUTCH_RELEASE_FACTOR, settings.max_rpm * FULL_ENGINE_BRAKE_SHARE, absf(gearbox_rpm))


## In first and reverse the engine starts above the wheels and they catch up as the vehicle
## gains speed, so the revs always rise. Every other gear is locked to the wheels.
func _closed_clutch_rpm(wheel_rpm: float) -> float:
	if gear > 1:
		return wheel_rpm
	var launch_rpm := lerpf(settings.idle_rpm, settings.max_rpm, LAUNCH_REV_SHARE)
	return maxf(wheel_rpm, launch_rpm + wheel_rpm * (1.0 - 1.0 / LAUNCH_END_FACTOR))
