class_name VehicleAxle
extends RefCounted

## Two wheels that share a steering angle, an anti-roll bar, a differential and the traction
## control between them.

const WHEELS := 2.0
## Times the tire's peak slip where traction control starts to cut, and where it cuts most.
const TRACTION_SLIP_START := 1.0
const TRACTION_SLIP_FULL := 4.0
## Share of the friction circle where cutting starts, and where it is at its most.
const TRACTION_OVERLOAD_START := 1.1
const TRACTION_OVERLOAD_FULL := 1.6
## Per second: cut fast, give back slowly.
const TRACTION_CUT_RATE := 8.0
const TRACTION_RECOVER_RATE := 3.0
## Per second, as brake pressure builds and lets go.
const TRACTION_BRAKE_BUILD_RATE := 5.0
const TRACTION_BRAKE_RELEASE_RATE := 3.0
## Share of the weak wheel's peak torque where the traction brake gets ready.
const TRACTION_BRAKE_READY_SHARE := 0.9
## Seconds to bring a spinning weak wheel back to road speed.
const SPIN_STOP_TIME := 0.2
## Speed difference at which the limited-slip clutches pass their full torque, rad/s.
const LIMITED_SLIP_FULL_DIFFERENCE := 2.0
## Driveline inertia one spinning wheel feels, alone and when both spin.
const LONE_SPIN_INERTIA_SHARE := 0.25
const SHARED_SPIN_INERTIA_SHARE := 0.5
## The wheel steering limit fades in between these speeds, m/s.
const STEER_LIMIT_START_SPEED := 1.0
const STEER_LIMIT_FULL_SPEED := 3.0
## ... and out between these angles of travel to the vehicle's axis, degrees.
const SIDEWAYS_START_ANGLE := 75.0
const SIDEWAYS_ANGLE := 90.0

var settings: VehicleAxleSettings
var left: RaycastWheel
var right: RaycastWheel
var is_rear := false

var _traction_scale := 1.0
var _traction_brake_level := 0.0


func _init(left_wheel: RaycastWheel, right_wheel: RaycastWheel) -> void:
	left = left_wheel
	right = right_wheel


func configure(axle_settings: VehicleAxleSettings, behind_center_of_mass: bool, ground_mask: int) -> void:
	settings = axle_settings
	is_rear = behind_center_of_mass
	left.configure(settings, -1.0, ground_mask)
	right.configure(settings, 1.0, ground_mask)


func reset_to_standstill() -> void:
	_traction_scale = 1.0
	_traction_brake_level = 0.0
	left.reset_to_standstill()
	right.reset_to_standstill()


## Ackermann angles: both wheels turn about one point on the turn centre line. steer_amount is
## the curvature of the turn, -1 (full left) to 1 (full right).
func steer(steer_amount: float, min_turn_radius: float, turn_center: float) -> void:
	var offset := settings.position - turn_center
	if is_zero_approx(offset) or is_zero_approx(steer_amount):
		left.steer_angle = 0.0
		right.steer_angle = 0.0
		return
	var turn_radius := min_turn_radius / absf(steer_amount)
	var half_track := settings.track_width * 0.5
	var inner := rad_to_deg(atan2(offset, turn_radius - half_track))
	var outer := rad_to_deg(atan2(offset, turn_radius + half_track))
	left.steer_angle = outer if steer_amount > 0.0 else -inner
	right.steer_angle = inner if steer_amount > 0.0 else -outer


## Turns each wheel back until it points no further from its line of travel than its tire's
## peak slip angle. counter_steer_strength holds back a wheel counter-steered past its line;
## closing (degrees) moves the window ahead of a slide that comes back.
func limit_steer(vehicle: RaycastVehicle, strength: float, counter_steer_strength: float, closing: float) -> void:
	_limit_wheel_steer(left, vehicle, strength, counter_steer_strength, closing)
	_limit_wheel_steer(right, vehicle, strength, counter_steer_strength, closing)


## grip_scale multiplies the grip of both tires.
func update_contacts(vehicle: RaycastVehicle, grip_scale: float) -> void:
	left.grip_scale = grip_scale
	right.grip_scale = grip_scale
	left.update_contact(vehicle)
	right.update_contact(vehicle)
	var anti_roll := (left.compression() - right.compression()) * settings.anti_roll_rate
	if left.is_grounded:
		left.add_suspension_force(anti_roll)
	if right.is_grounded:
		right.add_suspension_force(-anti_roll)


func is_driven() -> bool:
	return settings.drive_share > 0.0


func is_on_ground() -> bool:
	return left.is_grounded or right.is_grounded


## Torques in N·m, brakes per wheel. Traction control, differential, traction brake, wheels.
func simulate(vehicle: RaycastVehicle, axle_torque: float, driveline_inertia: float, brake_torque: float,
		handbrake_torque: float, assists: VehicleAssistState, delta: float) -> void:
	if assists.traction > 0.0:
		axle_torque *= VehicleMath.fade(1.0, _update_traction_control(axle_torque, assists, delta), assists.traction)
		axle_torque = VehicleMath.fade(axle_torque, _limit_to_peak(axle_torque, assists.drift_intent), assists.traction)
	# x is the left wheel, y the right one. An open differential splits evenly.
	var torques := Vector2.ONE * axle_torque / WHEELS
	if settings.limited_slip > 0.0 and (left.has_own_spin or right.has_own_spin):
		torques = _limit_slip(torques, axle_torque)
	var inertia_share := SHARED_SPIN_INERTIA_SHARE if left.has_own_spin and right.has_own_spin else LONE_SPIN_INERTIA_SHARE
	var wheel_inertia := driveline_inertia * inertia_share
	var spin_brakes := Vector2.ZERO
	if assists.traction > 0.0:
		var strength := _traction_brake_strength(torques, assists)
		_update_traction_brake_level(torques, strength, delta)
		spin_brakes = _spin_brakes(wheel_inertia, strength)
		torques = _brake_weak_wheel(torques, strength)
	left.simulate(vehicle, torques.x, wheel_inertia, brake_torque, handbrake_torque, spin_brakes.x, assists, delta)
	right.simulate(vehicle, torques.y, wheel_inertia, brake_torque, handbrake_torque, spin_brakes.y, assists, delta)


func _limit_wheel_steer(wheel: RaycastWheel, vehicle: RaycastVehicle, strength: float, counter_steer_strength: float, closing: float) -> void:
	var angle := wheel.steer_angle
	if is_zero_approx(angle):
		return
	var planar := vehicle.planar_velocity_at(wheel.position)
	var travel_angle := rad_to_deg(atan2(planar.x * VehicleMath.side_of(planar.y), absf(planar.y)))
	var amount := maxf(strength, counter_steer_strength) \
		* VehicleMath.share_between(STEER_LIMIT_START_SPEED, STEER_LIMIT_FULL_SPEED, planar.length()) \
		* VehicleMath.share_between(SIDEWAYS_ANGLE, SIDEWAYS_START_ANGLE, absf(travel_angle))
	if is_zero_approx(amount):
		return
	var window := settings.tire.lateral_peak_angle_degrees
	var centre := travel_angle - closing * VehicleMath.side_of(angle)
	var limited := clampf(angle, centre - window, centre + window)
	limited = clampf(limited, minf(angle, 0.0), maxf(angle, 0.0))
	wheel.steer_angle = lerpf(angle, limited, amount)


## The share of the drive torque that stays: cut while the wheels slip past their peak, or, in
## a slide the driver asks for, held to the drift angle instead.
func _update_traction_control(axle_torque: float, assists: VehicleAssistState, delta: float) -> float:
	var peak_slip := settings.tire.longitudinal_peak_slip
	var spin := maxf(_drive_slip(left, axle_torque), _drive_slip(right, axle_torque))
	var overload := maxf(left.drive_overload, right.drive_overload)
	var grip := minf(
		1.0 - VehicleMath.share_between(TRACTION_SLIP_START * peak_slip, TRACTION_SLIP_FULL * peak_slip, spin),
		1.0 - VehicleMath.share_between(TRACTION_OVERLOAD_START, TRACTION_OVERLOAD_FULL, overload))
	var target := lerpf(grip, assists.drift_drive, assists.drift_intent)
	var rate := TRACTION_CUT_RATE if target < _traction_scale else TRACTION_RECOVER_RATE
	_traction_scale = move_toward(_traction_scale, target, rate * delta)
	return _traction_scale


## Slip ratio the way the drive pushes, from the last step.
func _drive_slip(wheel: RaycastWheel, axle_torque: float) -> float:
	return maxf(wheel.slip_ratio * signf(axle_torque), 0.0) if wheel.is_grounded else 0.0


## No more drive than the stronger tire passes on at its peak, on both wheels.
func _limit_to_peak(axle_torque: float, drift_intent: float) -> float:
	var peak := WHEELS * maxf(left.peak_torque(), right.peak_torque())
	var is_against_roll := axle_torque * (left.forward_speed + right.forward_speed) < 0.0
	if peak <= 0.0 or absf(axle_torque) <= peak or is_against_roll:
		return axle_torque
	return lerpf(peak * signf(axle_torque), axle_torque, drift_intent)


## Limited-slip clutches: move torque from the faster to the slower wheel.
func _limit_slip(torques: Vector2, axle_torque: float) -> Vector2:
	var direction := VehicleMath.side_of(axle_torque)
	var difference := (left.turning_angular_velocity() - right.turning_angular_velocity()) * direction
	var transfer := settings.limited_slip * absf(axle_torque) / WHEELS \
		* clampf(difference / LIMITED_SLIP_FULL_DIFFERENCE, -1.0, 1.0) * direction
	return Vector2(torques.x - transfer, torques.y + transfer)


## The wheel whose tire passes on less torque.
func _is_left_weak() -> bool:
	return left.peak_torque() < right.peak_torque()


## Braking the weak wheel only helps while the strong one still holds.
func _traction_brake_strength(torques: Vector2, assists: VehicleAssistState) -> float:
	var is_left_weak := _is_left_weak()
	var strong_torque := absf(torques.y if is_left_weak else torques.x)
	var strong_peak := maxf(left.peak_torque(), right.peak_torque())
	var overload := strong_torque / strong_peak if strong_peak > 0.0 else INF
	return (1.0 - VehicleMath.share_between(1.0, RaycastWheel.SPIN_OVERLOAD, overload)) \
		* (1.0 - assists.traction_brake_release) * assists.traction


func _update_traction_brake_level(torques: Vector2, strength: float, delta: float) -> void:
	var is_left_weak := _is_left_weak()
	var weak := left if is_left_weak else right
	var weak_torque := absf(torques.x if is_left_weak else torques.y)
	var is_needed := weak_torque >= TRACTION_BRAKE_READY_SHARE * weak.peak_torque() or weak.has_own_spin
	var target := 1.0 if is_needed and strength > 0.0 else 0.0
	var rate := TRACTION_BRAKE_BUILD_RATE if target > _traction_brake_level else TRACTION_BRAKE_RELEASE_RATE
	_traction_brake_level = move_toward(_traction_brake_level, target, rate * delta)


## Brake torque that brings a spinning weak wheel back to road speed.
func _spin_brakes(wheel_inertia: float, strength: float) -> Vector2:
	var is_left_weak := _is_left_weak()
	var weak := left if is_left_weak else right
	if not (weak.has_own_spin and weak.is_grounded):
		return Vector2.ZERO
	var spin := absf(weak.angular_velocity - weak.rolling_angular_velocity())
	var brake := (weak.inertia + wheel_inertia) * spin / SPIN_STOP_TIME * strength * _traction_brake_level
	return Vector2(brake, 0.0) if is_left_weak else Vector2(0.0, brake)


## Takes the torque beyond its peak off the weak wheel.
func _brake_weak_wheel(torques: Vector2, strength: float) -> Vector2:
	var weak_peak := minf(left.peak_torque(), right.peak_torque())
	if _is_left_weak():
		torques.x = move_toward(torques.x, 0.0, maxf(absf(torques.x) - weak_peak, 0.0) * strength * _traction_brake_level)
	else:
		torques.y = move_toward(torques.y, 0.0, maxf(absf(torques.y) - weak_peak, 0.0) * strength * _traction_brake_level)
	return torques
