@icon("res://addons/raycast_vehicle/icons/raycast_vehicle.svg")
class_name RaycastVehicle
extends RigidBody3D

## A vehicle on raycast wheels. For the physics engine it is one box with a mass; springs,
## tires, engine, gears and driving assists are worked out here in every physics step and act
## as forces at the wheels' contact points.
##
## Add a CollisionShape3D, give it VehicleSettings, and write the *_input properties each
## physics tick (VehicleDriverInput does that for a player). The body faces -Z and its origin
## is on the ground under the standing vehicle. Mass, centre of mass, damping and the wheels
## come from the settings; wheels are created as RaycastWheel children.

## The vehicle drives on new settings: on entering the scene and after apply_settings().
signal settings_applied
## guide() took the vehicle over from its tires, or release() gave it back.
signal guided_changed(guided: bool)

const AIR_DENSITY := 1.225
## km/h below the speed limit where the drive starts to fade.
const SPEED_LIMIT_BAND := 2.0
## In an all-wheel-drive burnout the drive moves to this rear share.
const BURNOUT_REAR_SHARE := 0.7
## Grip left to the spinning tires in a burnout on the handbrake, so that even a weak engine
## breaks them loose and keeps them spinning.
const BURNOUT_GRIP := 0.35
## A vehicle moving backwards faster than this and further off its axis than the tangent below
## (30 degrees) slides with its tail swung round; it is not reversing.
const SLIDE_SPEED := 2.0
const BACKWARDS_TOLERANCE := 0.577
## The steering assist fades out between these speeds going backwards.
const REVERSE_FADE_START := 1.0
const REVERSE_FADE_END := 3.0

## Read when the vehicle enters the scene; the vehicle then works on its own copy. Use
## apply_settings() to change it while driving.
@export var settings: VehicleSettings
## Shared between vehicles unless you duplicate it. Changes act at once.
@export var assists: VehicleAssistSettings
## Names the ground under each wheel. Empty means dry asphalt everywhere.
@export var surface_provider: VehicleSurfaceProvider

## Inputs. Throttle: -1 to 1, negative drives backwards.
var throttle_input := 0.0
var brake_input := 0.0
var handbrake_input := 0.0
## -1 full left, 1 full right. It is the curvature of the turn, not a wheel angle.
var steer_input := 0.0
## Holds the undriven wheels with the brake and lets the driven ones spin, like a line lock.
var burnout_input := 0.0
## How far the engine revs before the gearbox shifts: 1 to the data sheet's shift points, 0 for
## a driver in no hurry.
var shift_urgency := 1.0

## Multipliers for damage, power-ups and the like.
var drive_torque_scale := 1.0
var tire_grip_scale := 1.0
## Off, the engine or motor stands still. Brakes and steering still work.
var drive_enabled := true

## Moved along a path by guide() instead of by its tires. Read only.
var is_guided := false

## Readouts. Speed over the ground along the vehicle's axis, m/s.
var speed_forward := 0.0
## The same, except that a car sliding with its tail swung round counts as going forwards.
var travel_speed := 0.0
## m/s², along the vehicle's axis.
var acceleration_forward := 0.0
var slide := VehicleSlideState.new()
## Null without a drive.
var drive: VehicleDrive
## Left and right wheel of each axle, front to back.
var wheels: Array[RaycastWheel] = []
var axles: Array[VehicleAxle] = []
## Of the tire that peaks first, degrees.
var peak_slip_angle := 1.0

var _guide := VehicleGuide.new()
var _steer_limiter := VehicleSteerLimiter.new()
var _front_assists := VehicleAssistState.new()
var _rear_assists := VehicleAssistState.new()
var _drive_share_total := 0.0
var _rear_drive_share_total := 0.0
## Metres ahead of the origin.
var _rear_axle_position := 0.0

## This step's snapshot of the body. Forces added during the step act only after it.
var _world_center_of_mass := Vector3.ZERO
var _local_velocity := Vector3.ZERO
var _local_angular_velocity := Vector3.ZERO
var _ground_velocity := Vector3.ZERO
var _planar_velocity := Vector2.ZERO
## Positive turning right, rad/s.
var _yaw_rate := 0.0
var _gravity := 0.0
var _handbrake := 0.0
var _drive_torque := 0.0
## 0 to 1, how far an all-wheel-drive burnout moves the drive to the rear.
var _burnout_to_rear := 0.0


func _ready() -> void:
	if not assists:
		assists = VehicleAssistSettings.new()
	if settings and axles.is_empty():
		apply_settings(settings)
	elif not settings:
		push_warning("%s has no VehicleSettings, so it is only a rigid body." % name)


## Takes a copy of new settings, also while driving: speed, gear and wheel spin carry on.
func apply_settings(new_settings: VehicleSettings) -> void:
	settings = new_settings.own_copy()
	_configure_body()
	_configure_axles()
	_configure_drive()
	_steer_limiter.configure(settings)
	settings_applied.emit()


## Puts the vehicle somewhere else at a standstill.
func teleport(pose: Transform3D) -> void:
	global_transform = pose
	linear_velocity = Vector3.ZERO
	angular_velocity = Vector3.ZERO
	reset_to_standstill()
	reset_physics_interpolation()


## Moves the vehicle along a path, for traffic: call it every physics step with where the
## vehicle is, how fast it goes (m/s) and how that changes (m/s²). The tires do no work, so it
## costs little, and the vehicle pushes what it meets as if it were immovable. Set steer_input,
## throttle_input and brake_input as on its tires. They don't move it, but the front wheels, the
## engine and its sound follow them. release() makes it a free vehicle again.
func guide(pose: Transform3D, speed: float, acceleration: float, delta: float) -> void:
	var is_new := not is_guided
	if is_new:
		is_guided = true
		freeze_mode = RigidBody3D.FREEZE_MODE_KINEMATIC
		freeze = true
		reset_to_standstill()
		set_physics_process(false)
		guided_changed.emit(true)
	global_transform = pose
	speed_forward = speed
	travel_speed = speed
	acceleration_forward = acceleration
	if axles.is_empty():
		return
	if is_new:
		_guide.start(self)
	else:
		_guide.follow(self, delta)


## Hands a guided vehicle back to its tires, moving at a velocity.
func release(velocity: Vector3) -> void:
	is_guided = false
	freeze = false
	linear_velocity = velocity
	angular_velocity = Vector3.ZERO
	set_physics_process(true)
	guided_changed.emit(false)


## Velocity of the vehicle, whatever moves it.
func current_velocity() -> Vector3:
	return -global_basis.z * speed_forward if is_guided else linear_velocity


## Forgets speeds, gear and assist states. Call it after stopping the body by hand.
func reset_to_standstill() -> void:
	speed_forward = 0.0
	travel_speed = 0.0
	acceleration_forward = 0.0
	_ground_velocity = Vector3.ZERO
	slide.reset_to_standstill()
	_steer_limiter.reset_to_standstill()
	if drive:
		drive.reset_to_standstill()
	for axle in axles:
		axle.reset_to_standstill()


## World velocity of a point fixed to the body.
func velocity_at(point: Vector3) -> Vector3:
	return linear_velocity + angular_velocity.cross(point - _world_center_of_mass)


## (right, forward) velocity over the ground of a point in body space, m/s.
func planar_velocity_at(local_point: Vector3) -> Vector2:
	var velocity := _local_velocity + _local_angular_velocity.cross(local_point - center_of_mass)
	return Vector2(velocity.x, -velocity.z)


func grounded_wheel_count() -> int:
	var count := 0
	for wheel in wheels:
		count += int(wheel.is_grounded)
	return count


func has_driven_ground_contact() -> bool:
	return axles.any(func(axle: VehicleAxle) -> bool: return axle.is_driven() and axle.is_on_ground())


## Lateral g the steering assist keeps a tall vehicle under. INF for one that slides before
## it tips.
func roll_grip() -> float:
	return _steer_limiter.roll_grip


func gear() -> int:
	return drive.gear if drive else 1


func rpm() -> float:
	return drive.rpm if drive and drive_enabled else 0.0


## rad/s the driven wheels turn, averaged by drive share: as they are, with rolling wheels at
## road speed, and without any slip.
func driven_wheel_speed() -> float:
	return _driven_average(func(wheel: RaycastWheel) -> float: return wheel.angular_velocity)


func driven_turning_speed() -> float:
	return _driven_average(func(wheel: RaycastWheel) -> float: return wheel.turning_angular_velocity())


func driven_rolling_speed() -> float:
	return _driven_average(func(wheel: RaycastWheel) -> float: return wheel.rolling_angular_velocity())


## The smallest slip ratio at which a driven tire grips most.
func driven_peak_slip() -> float:
	var slip := 1.0
	for axle in axles:
		if axle.is_driven():
			slip = minf(slip, axle.settings.tire.longitudinal_peak_slip)
	return slip


func _physics_process(delta: float) -> void:
	if axles.is_empty():
		return
	_clamp_input()
	_measure_motion(delta)
	_steer_and_touch_ground(delta)
	_handbrake = slide.limit_handbrake(self, _planar_velocity.length(), _yaw_rate, _gravity, delta)
	_update_drive_torque(delta)
	_update_assist_states()
	_simulate_axles(delta)
	_apply_air_drag()
	_update_speed(delta)


func _configure_body() -> void:
	mass = settings.mass
	center_of_mass_mode = CENTER_OF_MASS_MODE_CUSTOM
	center_of_mass = Vector3(0.0, settings.center_of_mass_height, -settings.center_of_mass_position)
	# Air drag and rolling resistance slow the vehicle; the engine's own damping would add to them.
	linear_damp_mode = DAMP_MODE_REPLACE
	linear_damp = 0.0
	angular_damp_mode = DAMP_MODE_REPLACE
	angular_damp = 0.0
	can_sleep = false


func _configure_axles() -> void:
	while axles.size() > settings.axles.size():
		var removed: VehicleAxle = axles.pop_back()
		removed.left.queue_free()
		removed.right.queue_free()
	while axles.size() < settings.axles.size():
		axles.append(VehicleAxle.new(_add_wheel("Left"), _add_wheel("Right")))
	wheels.clear()
	peak_slip_angle = INF
	_drive_share_total = 0.0
	_rear_drive_share_total = 0.0
	var rear_positions: Array[float] = []
	for index in axles.size():
		var axle := axles[index]
		var axle_settings := settings.axles[index]
		if not axle_settings.tire:
			axle_settings.tire = VehicleTireSettings.new()
		axle_settings.tire.prepare()
		var is_rear := axle_settings.position < settings.center_of_mass_position
		axle.configure(axle_settings, is_rear, settings.ground_mask)
		wheels.append_array([axle.left, axle.right])
		peak_slip_angle = minf(peak_slip_angle, axle_settings.tire.lateral_peak_angle_degrees)
		_drive_share_total += axle_settings.drive_share
		if is_rear:
			_rear_drive_share_total += axle_settings.drive_share
			rear_positions.append(axle_settings.position)
	_rear_axle_position = settings.turn_center
	if not rear_positions.is_empty():
		_rear_axle_position = rear_positions.reduce(func(sum: float, at: float) -> float: return sum + at) / rear_positions.size()


func _add_wheel(side_name: String) -> RaycastWheel:
	var wheel := RaycastWheel.new()
	wheel.name = "Wheel%d%s" % [axles.size(), side_name]
	add_child(wheel, false, Node.INTERNAL_MODE_BACK)
	return wheel


func _configure_drive() -> void:
	if not settings.drive:
		drive = null
	elif not drive or not drive.accept(settings.drive):
		drive = settings.drive.create_drive()


func _clamp_input() -> void:
	throttle_input = clampf(throttle_input, -1.0, 1.0)
	brake_input = clampf(brake_input, 0.0, 1.0)
	handbrake_input = clampf(handbrake_input, 0.0, 1.0)
	burnout_input = clampf(burnout_input, 0.0, 1.0)
	steer_input = clampf(steer_input, -1.0, 1.0)


## The body's motion over the ground, and what it says about slides.
func _measure_motion(delta: float) -> void:
	_world_center_of_mass = to_global(center_of_mass)
	_gravity = maxf(get_gravity().length(), 0.01)
	var to_local_axes := global_basis.inverse()
	_local_velocity = to_local_axes * (linear_velocity - _ground_velocity)
	_local_angular_velocity = to_local_axes * angular_velocity
	_yaw_rate = -_local_angular_velocity.y
	_planar_velocity = Vector2(_local_velocity.x, -_local_velocity.z)
	var rear_axle := Vector3(0.0, center_of_mass.y, -_rear_axle_position)
	slide.update(self, _planar_velocity, planar_velocity_at(rear_axle), delta)


## Steering comes before the contacts: a contact takes its directions from the steer angle.
func _steer_and_touch_ground(delta: float) -> void:
	var assist := assists.steering * (1.0 - VehicleMath.share_between(-REVERSE_FADE_START, -REVERSE_FADE_END, travel_speed))
	var steer := steer_input
	if assist > 0.0:
		var limited := _steer_limiter.limit(steer, _planar_velocity, _yaw_rate, _rear_slip_angle() / peak_slip_angle,
			settings.min_turn_radius(), _side_grip() * _gravity, _gravity,
			slide.drift_intent, slide.free_counter_steer(peak_slip_angle), delta)
		steer = VehicleMath.fade(steer, limited, assist)
	var closing := slide.steer_closing(self, assists.drift)
	for axle in axles:
		axle.steer(steer, settings.min_turn_radius(), settings.turn_center)
		if assist > 0.0:
			axle.limit_steer(self, (1.0 - slide.drift_intent) * assist, slide.counter_steer * assist, closing)
		var burnout_grip := lerpf(1.0, BURNOUT_GRIP, burnout_input * handbrake_input) if _spins_in_burnout(axle) else 1.0
		axle.update_contacts(self, burnout_grip)


func _update_drive_torque(delta: float) -> void:
	var is_driven_front_and_rear := _has_driven_front() and _has_driven_rear()
	_burnout_to_rear = burnout_input * slide.drift_intent if is_driven_front_and_rear else 0.0
	_drive_torque = drive.simulate(self, delta) if drive and drive_enabled else 0.0
	if settings.speed_limit_kmh > 0.0 and _drive_torque * speed_forward > 0.0:
		var speed_kmh := absf(speed_forward) * VehicleMath.KMH_PER_METRE_PER_SECOND
		_drive_torque *= VehicleMath.share_between(settings.speed_limit_kmh, settings.speed_limit_kmh - SPEED_LIMIT_BAND, speed_kmh)


func _update_assist_states() -> void:
	var drift_drive := 1.0
	if assists.drift > 0.0 and not _has_driven_front() and throttle_input != 0.0:
		drift_drive = VehicleMath.fade(1.0, slide.drift_drive(steer_input, _planar_velocity, assists.drift), assists.drift)
	for state: VehicleAssistState in [_front_assists, _rear_assists]:
		state.drift_intent = slide.drift_intent
		state.traction = assists.traction
		state.anti_lock = assists.brakes
		state.drift_drive = drift_drive
	_rear_assists.traction_brake_release = slide.drift_intent
	_rear_assists.cornering_brakes = (1.0 - slide.drift_intent) * assists.brakes
	_rear_assists.drift_grip = slide.drift_control * assists.drift
	_front_assists.traction_brake_release = slide.drift_intent * (1.0 - _burnout_to_rear)


func _simulate_axles(delta: float) -> void:
	var inertia_at_wheels := drive.driveline_inertia() if drive else 0.0
	for axle in axles:
		var drive_share := _drive_weight(axle) / _drive_share_total if _drive_share_total > 0.0 else 0.0
		var brake_share := 1.0 - burnout_input if _spins_in_burnout(axle) else 1.0
		axle.simulate(self, _drive_torque * drive_share, inertia_at_wheels * drive_share,
			settings.max_brake_torque * brake_input * brake_share * axle.settings.brake_share,
			settings.max_handbrake_torque * _handbrake * brake_share * axle.settings.handbrake_share,
			_rear_assists if axle.is_rear else _front_assists, delta)


## An axle's drive share; in an all-wheel-drive burnout moved towards the rear.
func _drive_weight(axle: VehicleAxle) -> float:
	var share := axle.settings.drive_share
	if _burnout_to_rear <= 0.0:
		return share
	var end_total := _rear_drive_share_total if axle.is_rear else _drive_share_total - _rear_drive_share_total
	var end_share := BURNOUT_REAR_SHARE if axle.is_rear else 1.0 - BURNOUT_REAR_SHARE
	return lerpf(share, share / end_total * _drive_share_total * end_share, _burnout_to_rear)


func _apply_air_drag() -> void:
	apply_central_force(-0.5 * AIR_DENSITY * settings.drag_area * linear_velocity.length() * linear_velocity)


## Speeds for the next step, over the ground the wheels stand on.
func _update_speed(delta: float) -> void:
	_ground_velocity = Vector3.ZERO
	var grounded := grounded_wheel_count()
	for wheel in wheels:
		if wheel.is_grounded:
			_ground_velocity += wheel.ground_velocity / grounded
	var relative := linear_velocity - _ground_velocity
	var forward := -relative.dot(global_basis.z)
	var sideways := relative.dot(global_basis.x)
	acceleration_forward = (forward - speed_forward) / delta
	speed_forward = forward
	travel_speed = forward
	var planar_speed := Vector2(sideways, forward).length()
	if forward < 0.0 and planar_speed >= SLIDE_SPEED and absf(sideways) > -forward * BACKWARDS_TOLERANCE:
		travel_speed = planar_speed


## A burnout spins the driven rear, or the front of a front-wheel drive; foot brake and handbrake
## hold the rest.
func _spins_in_burnout(axle: VehicleAxle) -> bool:
	return axle.is_driven() and (axle.is_rear or not _has_driven_rear())


func _has_driven_rear() -> bool:
	return _rear_drive_share_total > 0.0


func _has_driven_front() -> bool:
	return _drive_share_total > _rear_drive_share_total


## The larger slip angle of the rear wheels in the last step, degrees.
func _rear_slip_angle() -> float:
	var largest := 0.0
	for axle in axles:
		if axle.is_rear:
			largest = maxf(largest, maxf(axle.left.slip_angle, axle.right.slip_angle))
	return largest


## Peak side grip of the weakest tire on the slipperiest ground under the wheels, in g.
func _side_grip() -> float:
	var weakest_tire := INF
	var slipperiest := INF
	for axle in axles:
		weakest_tire = minf(weakest_tire, axle.settings.tire.lateral_peak * axle.settings.tire.grip)
		for wheel: RaycastWheel in [axle.left, axle.right]:
			if wheel.is_grounded:
				slipperiest = minf(slipperiest, wheel.surface_grip)
	return weakest_tire * tire_grip_scale * (slipperiest if slipperiest < INF else 1.0)


func _driven_average(speed_of: Callable) -> float:
	if _drive_share_total <= 0.0:
		return 0.0
	if is_guided:
		return speed_forward / wheels[0].radius
	var sum := 0.0
	for axle in axles:
		if axle.is_driven():
			sum += axle.settings.drive_share * 0.5 * (speed_of.call(axle.left) + speed_of.call(axle.right))
	return sum / _drive_share_total
