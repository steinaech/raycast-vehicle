@icon("res://addons/raycast_vehicle/icons/raycast_vehicle.svg")
class_name VehicleDriverInput
extends Node

## A player's controls for a RaycastVehicle. The brake reverses once the vehicle has stopped,
## and throttle with the brake or the handbrake near a standstill makes a burnout. With the
## handbrake, steering turns the burnout into a donut.
##
## A key is a switch, not a pedal: held, it would spin the wheels and lock the brakes. So a key
## builds up to what the tires pass on. Triggers and sticks go through unchanged. Steering has
## no ramp; a late counter-steer cannot catch a slide.
##
## Put this node above the vehicle in the tree, so its input reaches the same physics step.

const DIRECTION_CHANGE_SPEED := 1.0
const BURNOUT_SPEED := 10.0 / VehicleMath.KMH_PER_METRE_PER_SECOND
## Without the handbrake a burnout is over above this speed.
const BURNOUT_END_SPEED := 20.0 / VehicleMath.KMH_PER_METRE_PER_SECOND
const PRESSED := 0.05
## Stick or trigger travel that counts as using the controller.
const ANALOG_ACTIVITY := 0.2

## Throttle key: per second until the vehicle pulls, at least this hard (m/s²) ...
const CATCH_UP_RATE := 5.0
const PULLING_ACCELERATION := 0.2
## ... then this many seconds on top, up to the first speed, longer in proportion to the second.
const BUILD_UP_TIME := 0.6
const BUILD_UP_SPEED := 30.0 / VehicleMath.KMH_PER_METRE_PER_SECOND
const BUILD_UP_MAX_SPEED := 80.0 / VehicleMath.KMH_PER_METRE_PER_SECOND
## While driven wheels carry more than their tires pass on, the throttle limit falls in
## proportion; while they grip it grows by this factor per LIMIT_GROWTH_TIME.
const LIMIT_GROWTH := 1.1
const LIMIT_GROWTH_TIME := 0.02
const MIN_THROTTLE_LIMIT := 0.15
## Below this the brake key is full at once, so the vehicle holds on a slope.
const FULL_BRAKE_SPEED := 2.0

@export var vehicle: RaycastVehicle
## Off, every control is let go.
@export var enabled := true
## Builds keyboard throttle and brake up to what the tires pass on.
@export var pedal_ramps := true
## Seconds the brake key takes to reach the tires' peak. 0 bites at once.
@export_range(0.0, 1.0, 0.01, "suffix:s") var brake_build_up_time := 0.08
## Holds the brake while the vehicle stands and no pedal is pressed.
@export var hold_at_standstill := true
@export_range(0.0, 2.0, 0.05, "suffix:m/s") var hold_speed := 0.3

@export_group("Actions")
@export var throttle_action := &"ui_up"
@export var brake_action := &"ui_down"
@export var steer_left_action := &"ui_left"
@export var steer_right_action := &"ui_right"
@export var handbrake_action := &"ui_select"

var _is_on_keys := true
var _is_burnout := false
## Throttle key state: the pedal, where the vehicle started to pull (negative: not yet), and
## seconds held since.
var _throttle := 0.0
var _pulling_throttle := -1.0
var _held_since_pulling := 0.0
var _throttle_limit := 1.0
var _brake_held := 0.0


func _input(event: InputEvent) -> void:
	if event is InputEventKey:
		_is_on_keys = true
	elif event is InputEventJoypadButton or (event is InputEventJoypadMotion and absf(event.axis_value) > ANALOG_ACTIVITY):
		_is_on_keys = false


func _physics_process(delta: float) -> void:
	if not vehicle:
		return
	var forward := _strength(throttle_action)
	var backward := _strength(brake_action)
	vehicle.steer_input = _strength(steer_right_action) - _strength(steer_left_action)
	vehicle.handbrake_input = _strength(handbrake_action)
	_update_burnout(forward, backward, vehicle.handbrake_input)
	vehicle.burnout_input = float(_is_burnout)

	var drive := forward
	var brake := backward
	if forward <= PRESSED and backward > PRESSED and vehicle.travel_speed < DIRECTION_CHANGE_SPEED:
		drive = -backward
		brake = 0.0
	elif forward > PRESSED and vehicle.travel_speed < -DIRECTION_CHANGE_SPEED:
		drive = 0.0
		brake = forward
	vehicle.throttle_input = _ramp_throttle(absf(drive), signf(drive), delta) * signf(drive)
	vehicle.brake_input = _ramp_brake(brake, delta)
	if hold_at_standstill and is_zero_approx(drive) and is_zero_approx(brake) and absf(vehicle.speed_forward) < hold_speed:
		vehicle.brake_input = 1.0
	if _is_burnout and vehicle.handbrake_input > PRESSED:
		# Held still going straight; steering lets the front roll, so the rear swings round it.
		vehicle.brake_input = maxf(vehicle.brake_input, 1.0 - absf(vehicle.steer_input))


func _strength(action: StringName) -> float:
	return Input.get_action_strength(action) if enabled else 0.0


## Throttle with the brake or handbrake near a standstill starts it. With the handbrake held it
## lasts as long as the throttle stays down, however fast the donut gets. Without, it ends once
## the vehicle drives off, so a later handbrake pull locks the rear as usual.
func _update_burnout(forward: float, backward: float, handbrake: float) -> void:
	var speed := vehicle.current_velocity().length()
	var is_held := backward > PRESSED or handbrake > PRESSED
	if forward <= PRESSED:
		_is_burnout = false
	elif is_held and speed < BURNOUT_SPEED:
		_is_burnout = true
	elif backward > PRESSED or (handbrake <= PRESSED and speed > BURNOUT_END_SPEED):
		_is_burnout = false


func _ramp_throttle(pedal: float, direction: float, delta: float) -> float:
	if pedal <= PRESSED:
		_throttle = 0.0
		_pulling_throttle = -1.0
		_held_since_pulling = 0.0
		_throttle_limit = 1.0
		return 0.0
	if not pedal_ramps or not _is_on_keys:
		return pedal
	if _pulling_throttle < 0.0:
		_throttle = move_toward(_throttle, pedal, CATCH_UP_RATE * delta)
		if vehicle.acceleration_forward * direction >= PULLING_ACCELERATION or _throttle >= pedal:
			_pulling_throttle = _throttle
	else:
		_held_since_pulling += delta
		var stretch := clampf(absf(vehicle.speed_forward), BUILD_UP_SPEED, BUILD_UP_MAX_SPEED) / BUILD_UP_SPEED
		var share := clampf(_held_since_pulling / (BUILD_UP_TIME * stretch), 0.0, 1.0)
		_throttle = lerpf(_pulling_throttle, pedal, share * share)
	_update_throttle_limit(delta)
	# In a slide the driver asks for, spinning wheels are wanted.
	return lerpf(minf(_throttle, _throttle_limit), pedal, vehicle.slide.drift_intent)


func _update_throttle_limit(delta: float) -> void:
	var overload := _drive_overload()
	if overload > 1.0:
		_throttle_limit = maxf(minf(_throttle_limit, _throttle) / overload, MIN_THROTTLE_LIMIT)
	else:
		_throttle_limit = minf(_throttle_limit * pow(LIMIT_GROWTH, delta / LIMIT_GROWTH_TIME), 1.0)


## The largest share of its peak torque a driven wheel carried in the last step.
func _drive_overload() -> float:
	var largest := 0.0
	for axle in vehicle.axles:
		if not axle.is_driven():
			continue
		for wheel: RaycastWheel in [axle.left, axle.right]:
			var peak := wheel.peak_torque()
			if peak > 0.0:
				largest = maxf(largest, absf(wheel.drive_torque) / peak)
	return largest


func _ramp_brake(pedal: float, delta: float) -> float:
	if pedal <= PRESSED:
		_brake_held = 0.0
		return 0.0
	if not pedal_ramps or not _is_on_keys or absf(vehicle.travel_speed) < FULL_BRAKE_SPEED:
		return pedal
	_brake_held += delta
	var share := _brake_held / brake_build_up_time if brake_build_up_time > 0.0 else 1.0
	if share >= 1.0 and vehicle.assists.brakes > 0.0:
		return pedal # The anti-lock brakes hold each wheel at its peak from here.
	return minf(pedal, _brake_at_peak() * minf(share, 1.0))


## The pedal at which the braked wheels together get all the brake torque their tires pass on.
func _brake_at_peak() -> float:
	var peak := 0.0
	var available := 0.0
	for axle in vehicle.axles:
		if axle.settings.brake_share > 0.0:
			peak += axle.left.peak_brake_torque() + axle.right.peak_brake_torque()
			available += VehicleAxle.WHEELS * vehicle.settings.max_brake_torque * axle.settings.brake_share
	return clampf(peak / available, 0.0, 1.0) if available > 0.0 else 1.0
