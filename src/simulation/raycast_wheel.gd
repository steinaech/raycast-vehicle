class_name RaycastWheel
extends RayCast3D

## One wheel of a RaycastVehicle: a ray down from its suspension mount, a spring and damper,
## a tire, and the wheel's own spin. The vehicle creates these from its settings. Everything
## under "Readouts" is for visuals, sound and effects; nothing outside the simulation should
## write to a wheel, except a VehicleSurfaceProvider setting the surface.
##
## Three states decide which grip a tire has: it rolls (never past its peak), it spins (torque
## broke it loose, and it keeps a speed of its own), or the brake holds it still.

## Below this speed a braked wheel holds with static friction.
const HOLD_SPEED := 0.4
## Share of its peak a wheel may still brake with while cornering takes all its grip.
const MIN_CORNERING_BRAKE_SHARE := 0.2
## Share of its peak torque above which a driven wheel breaks loose.
const SPIN_OVERLOAD := 1.25
## Slip speed below which a loose wheel grips again, also at a standstill.
const MIN_SPIN_SPEED := 1.0
## Bearings and brake pads on a wheel in the air, N·m.
const AIRBORNE_DRAG_TORQUE := 5.0
## Rolling resistance fades out below this speed, so a parked car is not pushed.
const ROLLING_RESISTANCE_SPEED := 0.1
## Keeps the tangent of a slip angle finite near 90 degrees.
const MAX_COMBINED_SLIP_ANGLE := 1.5
const MIN_GRIP := 0.001
## A rolling wheel does not integrate its speed. It restarts at road speed in every step and
## carries the step's torque as a small speed difference, which the tire then reads as slip.
## The tire curves are tuned for the difference a torque makes in this time, so it is fixed
## here and does not depend on the physics tick rate.
const ROLLING_TORQUE_TIME := 0.02
## Least share of the ground normal along the strut.
const MIN_STRUT_ALIGNMENT := 0.25
## Up component of the ground normal: level up to 3 degrees, tilted from 10, steep from 60.
const LEVEL_GROUND_NORMAL := 0.9986
const TILTED_GROUND_NORMAL := 0.985
const STEEP_GROUND_NORMAL := 0.5

## -1 left, 1 right.
var side := 1.0
var settings: VehicleAxleSettings
var radius := 0.35
var inertia := 1.0

## Set by the axle before the contact. Degrees, positive to the right.
var steer_angle := 0.0

## Set by the surface provider in every step.
var surface_id := &""
var surface_grip := 1.0
## Multiplier on the tire's grip, set by the vehicle before each contact.
var grip_scale := 1.0
var surface_rolling_resistance := 0.0

## Readouts.
var is_grounded := false
var contact_point := Vector3.ZERO
var contact_normal := Vector3.UP
## The rigid body the wheel stands on, or null.
var ground_body: RigidBody3D
var ground_velocity := Vector3.ZERO
## From the mount down to the wheel centre.
var spring_length := 0.0
## N pressing the tire onto the ground.
var suspension_force := 0.0
## Speed over the ground along and across the wheel, m/s.
var forward_speed := 0.0
var side_speed := 0.0
## -1 to 1. For a rolling wheel this is the slip a real tire would have for its force.
var slip_ratio := 0.0
## Degrees, 0 to 90.
var slip_angle := 0.0
var is_rolling := false
var is_spinning := false
## The brake holds the wheel still while the ground moves under it.
var is_locked := false
var is_anti_lock_active := false
## rad/s to turn the visible wheel with. Free of the one-step torque of angular_velocity.
var shown_angular_velocity := 0.0
## The force on the body in the last step.
var force := Vector3.ZERO

## Simulation state the axle and the drive read.
var angular_velocity := 0.0
## The wheel keeps a speed of its own: it spins or is in the air.
var has_own_spin := false
var drive_torque := 0.0
var brake_torque := 0.0
## Share of the friction circle used while driving, from the last step.
var drive_overload := 0.0

var _forward := Vector3.FORWARD
var _right := Vector3.RIGHT
var _driveline_inertia := 0.0
## Tire, surface and vehicle grip together, on the unit curves.
var _grip_factor := 1.0
var _longitudinal_peak_grip := 1.0
var _lateral_peak_grip := 1.0
var _longitudinal_grip := 0.0
var _lateral_grip := 0.0
## Side grip before the friction circle.
var _cornering_grip := 0.0
## The tire's braking_grip while the foot brake slows the wheel, otherwise 1.
var _braking_grip := 1.0
## The anti-lock brakes keep the wheel within its peak in this step.
var _is_anti_locked := false


func configure(axle_settings: VehicleAxleSettings, wheel_side: float, ground_mask: int) -> void:
	if settings and radius != axle_settings.wheel_radius:
		# Keep the tread's speed, so a new wheel size rolls on instead of skidding.
		angular_velocity *= radius / axle_settings.wheel_radius
	settings = axle_settings
	side = wheel_side
	radius = settings.wheel_radius
	inertia = settings.wheel_inertia()
	position = Vector3(side * settings.track_width * 0.5, settings.mount_height, -settings.position)
	target_position = Vector3.DOWN * (settings.suspension_travel + radius)
	collision_mask = ground_mask
	enabled = false
	if not is_grounded:
		spring_length = settings.suspension_travel


func compression() -> float:
	return settings.suspension_travel - spring_length


## The most torque the tire passes on to the ground right now, N·m.
func peak_torque() -> float:
	return _longitudinal_peak_grip * suspension_force * radius


## The most foot brake torque the tire passes on, N·m.
func peak_brake_torque() -> float:
	return peak_torque() * settings.tire.braking_grip


## rad/s of a part that turns with the road, such as an engine behind a closed clutch: road
## speed while the wheel rolls, its own spin once it has broken loose.
func turning_angular_velocity() -> float:
	return angular_velocity if has_own_spin else forward_speed / radius


## rad/s without any slip.
func rolling_angular_velocity() -> float:
	return forward_speed / radius


## m/s the tread rubs over the ground, from the shown speed. For smoke, marks and squeal.
func shown_slip_speed() -> float:
	return shown_angular_velocity * radius - forward_speed if is_grounded else 0.0


func reset_to_standstill() -> void:
	angular_velocity = 0.0
	shown_angular_velocity = 0.0
	has_own_spin = false
	is_spinning = false
	drive_overload = 0.0
	drive_torque = 0.0
	brake_torque = 0.0
	_longitudinal_grip = 0.0
	_lateral_grip = 0.0
	_cornering_grip = 0.0


## Stands and rolls without slip at a speed, for a vehicle that is moved along a path.
func roll_along(speed: float) -> void:
	is_grounded = true
	spring_length = settings.mount_height - radius
	forward_speed = speed
	angular_velocity = speed / radius
	shown_angular_velocity = angular_velocity


## Casts the ray, then works out spring force and the speeds the tire sees.
func update_contact(vehicle: RaycastVehicle) -> void:
	force_raycast_update()
	var collider := get_collider() if is_colliding() else null
	is_grounded = collider != null
	if not is_grounded:
		_leave_ground()
		return
	contact_point = get_collision_point()
	contact_normal = get_collision_normal()
	if contact_normal.is_zero_approx():
		contact_normal = Vector3.UP
	spring_length = global_position.distance_to(contact_point) - radius
	ground_body = collider as RigidBody3D
	ground_velocity = _velocity_of(collider, contact_point)
	_read_surface(vehicle, collider)
	var relative_velocity := vehicle.velocity_at(contact_point) - ground_velocity
	_update_suspension(vehicle.global_basis.y, relative_velocity)
	var heading := vehicle.global_basis * (Basis(Vector3.UP, -deg_to_rad(steer_angle)) * Vector3.FORWARD)
	_forward = heading.slide(contact_normal).normalized()
	_right = _forward.cross(contact_normal)
	forward_speed = relative_velocity.dot(_forward)
	side_speed = relative_velocity.dot(_right)


## The anti-roll bar's part of the load.
func add_suspension_force(extra: float) -> void:
	suspension_force = maxf(suspension_force + extra, 0.0)


## Torques in N·m. Order matters: brake limit, tire force from the spin the last step left,
## new spin, and the brake last, so it can stop the wheel but never turn it backwards.
func simulate(vehicle: RaycastVehicle, wheel_drive_torque: float, driveline_inertia: float, foot_brake_torque: float,
		handbrake_torque: float, spin_brake: float, assists: VehicleAssistState, delta: float) -> void:
	drive_torque = wheel_drive_torque
	_driveline_inertia = driveline_inertia
	_limit_brake(foot_brake_torque, handbrake_torque, assists)
	if is_grounded:
		_apply_tire_force(vehicle, assists, delta)
	else:
		_reset_tire()
	_update_spin(spin_brake, delta)
	_apply_brake(delta)
	shown_angular_velocity = angular_velocity
	if is_rolling:
		shown_angular_velocity = (forward_speed + slip_ratio * absf(forward_speed)) / radius


func _leave_ground() -> void:
	spring_length = settings.suspension_travel
	suspension_force = 0.0
	ground_body = null
	ground_velocity = Vector3.ZERO
	forward_speed = 0.0
	side_speed = 0.0


static func _velocity_of(collider: Object, point: Vector3) -> Vector3:
	if collider is RigidBody3D or collider is AnimatableBody3D:
		var state := PhysicsServer3D.body_get_direct_state(collider.get_rid())
		return state.get_velocity_at_local_position(point - collider.global_position) if state else Vector3.ZERO
	if collider is StaticBody3D:
		return collider.constant_linear_velocity + collider.constant_angular_velocity.cross(point - collider.global_position)
	return Vector3.ZERO


func _read_surface(vehicle: RaycastVehicle, collider: Object) -> void:
	surface_id = &""
	surface_grip = 1.0
	surface_rolling_resistance = 0.0
	if vehicle.surface_provider:
		vehicle.surface_provider.apply_to(self, collider, contact_point)
	_grip_factor = maxf(settings.tire.grip * surface_grip * vehicle.tire_grip_scale * grip_scale, MIN_GRIP)
	_longitudinal_peak_grip = settings.tire.longitudinal_peak * _grip_factor
	_lateral_peak_grip = settings.tire.lateral_peak * _grip_factor


func _update_suspension(up: Vector3, relative_velocity: Vector3) -> void:
	var compression_speed := -relative_velocity.dot(up)
	if contact_normal.y < LEVEL_GROUND_NORMAL:
		var along_normal := -relative_velocity.dot(contact_normal) / maxf(up.dot(contact_normal), MIN_STRUT_ALIGNMENT)
		compression_speed = VehicleMath.blend(along_normal, compression_speed,
			VehicleMath.share_between(TILTED_GROUND_NORMAL, LEVEL_GROUND_NORMAL, contact_normal.y))
	suspension_force = maxf(settings.spring_rate * compression() + settings.damper_rate * compression_speed, 0.0)


## Anti-lock: no more brake torque than the tire passes on, less where cornering needs grip.
## The handbrake is not limited; locking the rear is its job.
func _limit_brake(foot_brake_torque: float, handbrake_torque: float, assists: VehicleAssistState) -> void:
	is_anti_lock_active = false
	var is_within_peak := false
	if assists.anti_lock > 0.0 and is_grounded:
		var cornering := minf(absf(_cornering_grip) / _lateral_peak_grip, 1.0)
		var share := maxf(sqrt(1.0 - cornering * cornering), MIN_CORNERING_BRAKE_SHARE)
		var peak := peak_brake_torque() * lerpf(1.0, share, assists.cornering_brakes)
		var limited := VehicleMath.fade(foot_brake_torque, minf(foot_brake_torque, peak), assists.anti_lock)
		is_anti_lock_active = limited < foot_brake_torque and absf(forward_speed) >= HOLD_SPEED
		is_within_peak = limited <= peak
		foot_brake_torque = limited
		if is_anti_lock_active and drive_torque * forward_speed < 0.0:
			# Engine braking on top would take the wheel past its peak again.
			drive_torque = VehicleMath.fade(drive_torque, 0.0, assists.anti_lock)
	_is_anti_locked = is_within_peak and foot_brake_torque > 0.0 and foot_brake_torque >= handbrake_torque
	brake_torque = maxf(foot_brake_torque, handbrake_torque)
	var is_foot_braking := foot_brake_torque > 0.0 and foot_brake_torque >= handbrake_torque
	_braking_grip = settings.tire.braking_grip if is_foot_braking else 1.0


func _apply_tire_force(vehicle: RaycastVehicle, assists: VehicleAssistState, delta: float) -> void:
	_update_grip(assists.drift_grip, delta)
	_limit_by_wheel_torque(delta)
	_apply_friction_circle(assists.drift_intent)
	var tire_load := suspension_force
	var rolling := -(settings.tire.rolling_resistance + surface_rolling_resistance) * clampf(forward_speed / ROLLING_RESISTANCE_SPEED, -1.0, 1.0)
	force = contact_normal * tire_load * _upright_share(vehicle.global_basis.y) \
		+ _forward * (_longitudinal_grip + rolling) * tire_load \
		+ _right * _lateral_grip * tire_load
	_push_vehicle(vehicle)
	if ground_body and not ground_body.freeze:
		ground_body.apply_force(-force, contact_point - ground_body.global_position)


## Hands the tire's force to the body. Braking beyond what a real tire holds acts level with the
## centre of mass.
func _push_vehicle(vehicle: RaycastVehicle) -> void:
	var arm := contact_point - vehicle.global_position
	if _braking_grip <= 1.0:
		vehicle.apply_force(force, arm)
		return
	var extra_braking := _forward * _longitudinal_grip * (1.0 - 1.0 / _braking_grip) * suspension_force
	var up := vehicle.global_basis.y
	var rise := (vehicle.to_global(vehicle.center_of_mass) - contact_point).dot(up)
	vehicle.apply_force(force - extra_braking, arm)
	vehicle.apply_force(extra_braking, arm + up * rise)


## The share of the strut's force along the ground normal. On steep ground it goes by the
## angle to the ground instead of the angle to the vertical.
func _upright_share(up: Vector3) -> float:
	if contact_normal.y >= STEEP_GROUND_NORMAL:
		return up.y
	return lerpf(up.dot(contact_normal), up.y, maxf(contact_normal.y, 0.0) / STEEP_GROUND_NORMAL)


func _update_grip(drift_grip: float, delta: float) -> void:
	var tire := settings.tire
	var slip_speed := angular_velocity * radius - forward_speed
	var speed := absf(forward_speed)
	slip_ratio = clampf(slip_speed / speed, -1.0, 1.0) if speed > 0.0 else signf(slip_speed)
	var slip_angle_radians := atan2(absf(side_speed), speed)
	slip_angle = rad_to_deg(slip_angle_radians)

	var is_braking := brake_torque > 0.0
	var is_holding := is_braking and speed < HOLD_SPEED
	is_locked = is_braking and angular_velocity == 0.0 and not _is_anti_locked
	_update_spinning(slip_speed, speed)
	is_rolling = not is_holding and not is_locked and not is_spinning

	# A rolling wheel is never past its peak; the anti-lock brakes hold theirs right at it.
	var curve_slip := absf(slip_ratio)
	if is_rolling:
		curve_slip = tire.longitudinal_peak_slip if is_anti_lock_active else minf(curve_slip, tire.longitudinal_peak_slip)
	var target := Vector2(tire.lateral.sample(slip_angle_radians / (PI * 0.5)), tire.longitudinal.sample(curve_slip))
	if not is_holding and (is_locked or is_spinning):
		var rolling_side_grip := target.x
		# A spinning wheel's slip is not cut off at 1: rubbing fast, it has little side grip.
		var free_slip := absf(slip_speed) / speed if is_spinning and speed > 0.0 else absf(slip_ratio)
		target = _combine_slip(slip_angle_radians, free_slip, target)
		if is_spinning and not is_locked:
			target.x = lerpf(target.x, rolling_side_grip, drift_grip)
	target.x *= -signf(side_speed)
	target.y *= signf(slip_ratio)
	if is_holding:
		target.y = -signf(forward_speed)
	target *= _grip_factor
	if target.y * forward_speed >= 0.0:
		_braking_grip = 1.0 # The engine wins; a touch of brake must not help it pull.
	target.y *= _braking_grip

	# The force follows its target over the distance the tire slips.
	_longitudinal_grip = VehicleMath.blend(_longitudinal_grip, target.y, absf(slip_speed) * delta / tire.longitudinal_relaxation_length)
	_lateral_grip = VehicleMath.blend(_lateral_grip, target.x, absf(side_speed) * delta / tire.lateral_relaxation_length)


## A driven wheel breaks loose above its peak torque and stays loose until the tire has slowed
## it back to the slip of its peak.
func _update_spinning(slip_speed: float, speed: float) -> void:
	var torque := absf(drive_torque)
	var peak := peak_torque()
	var is_overloaded := torque > SPIN_OVERLOAD * peak
	var is_loose := has_own_spin and settings.drive_share > 0.0 and (torque > peak
		or absf(slip_speed) > maxf(settings.tire.longitudinal_peak_slip * speed, MIN_SPIN_SPEED))
	is_spinning = is_overloaded or is_loose


## Grip (across, along) of a tire that slides both ways at once: one combined slip read from
## both curves and split by direction.
func _combine_slip(slip_angle_radians: float, longitudinal_slip: float, separate: Vector2) -> Vector2:
	var tire := settings.tire
	var lateral_slip := tan(minf(slip_angle_radians, MAX_COMBINED_SLIP_ANGLE))
	var slip := Vector2(lateral_slip, longitudinal_slip)
	if slip.is_zero_approx():
		return separate
	var lateral_peak_slip := tan(deg_to_rad(tire.lateral_peak_angle_degrees))
	var combined := Vector2(slip.x / lateral_peak_slip, slip.y / tire.longitudinal_peak_slip).length()
	var direction := slip.normalized()
	return Vector2(
		tire.lateral.sample(atan(combined * lateral_peak_slip) / (PI * 0.5)) * direction.x,
		tire.longitudinal.sample(combined * tire.longitudinal_peak_slip) * direction.y)


## The tire passes on no more torque than the wheel got in this step.
func _limit_by_wheel_torque(delta: float) -> void:
	if brake_torque > 0.0 and absf(forward_speed) < HOLD_SPEED:
		return
	var speed_difference := absf(angular_velocity - forward_speed / radius)
	var spin_torque := (inertia + _driveline_inertia) * speed_difference / delta if is_spinning \
		else inertia * speed_difference / ROLLING_TORQUE_TIME
	var limit := maxf(spin_torque, brake_torque) / radius / suspension_force if suspension_force > 0.0 else 0.0
	_longitudinal_grip = clampf(_longitudinal_grip, -limit, limit)


## Along and across share one budget of grip.
func _apply_friction_circle(drift_intent: float) -> void:
	_cornering_grip = _lateral_grip
	drive_overload = 0.0
	if not is_rolling:
		return
	var used := Vector2(_lateral_grip / _lateral_peak_grip, _longitudinal_grip / (_longitudinal_peak_grip * _braking_grip)).length()
	if drive_torque * forward_speed > 0.0:
		drive_overload = used
	if used > 1.0:
		# In a slide the driver asks for, the circle steps back, but not under anti-lock brakes.
		var share := 1.0 / used if _is_anti_locked else lerpf(1.0 / used, 1.0, drift_intent)
		_longitudinal_grip *= share
		_lateral_grip *= share
	slip_ratio = settings.tire.slip_at_grip(absf(_longitudinal_grip) / (_grip_factor * _braking_grip)) * signf(_longitudinal_grip)


func _reset_tire() -> void:
	force = Vector3.ZERO
	slip_ratio = 0.0
	slip_angle = 0.0
	is_rolling = false
	is_spinning = false
	is_locked = false
	drive_overload = 0.0
	_longitudinal_grip = 0.0
	_lateral_grip = 0.0
	_cornering_grip = 0.0


func _update_spin(spin_brake: float, delta: float) -> void:
	if is_grounded and not is_spinning:
		angular_velocity = forward_speed / radius + drive_torque / inertia * ROLLING_TORQUE_TIME
		has_own_spin = false
		return
	var turned_inertia := inertia + _driveline_inertia
	var spin := angular_velocity if has_own_spin else shown_angular_velocity
	spin += (drive_torque - _longitudinal_grip * suspension_force * radius) / turned_inertia * delta
	if is_grounded:
		angular_velocity = move_toward(spin, forward_speed / radius, spin_brake / turned_inertia * delta)
	else:
		angular_velocity = move_toward(spin, 0.0, AIRBORNE_DRAG_TORQUE / turned_inertia * delta)
	has_own_spin = true


func _apply_brake(delta: float) -> void:
	var change := brake_torque / (inertia + _driveline_inertia) * delta if has_own_spin \
		else brake_torque / inertia * ROLLING_TORQUE_TIME
	angular_velocity = move_toward(angular_velocity, 0.0, change)
