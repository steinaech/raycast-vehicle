class_name VehicleSlideState
extends RefCounted

## How the vehicle slides, and what the driver wants from it. drift_intent rises when the
## driver asks for a slide (handbrake or burnout), drift_control when they hold one with
## counter-steer and throttle, and counter_steer tells the steering assist to stay out of the
## way. The drift assist's limits on handbrake and drive follow from these.

## Per second: a tap of the handbrake is a third, held it is full after 0.3 s.
const DRIFT_INTENT_RISE := 3.3
const DRIFT_INTENT_FALL := 1.0
## Slower than this the direction of travel is mostly noise, (m/s)².
const MIN_SLIDE_SPEED_SQUARED := 1.0
## A burnout asks to slide fully up to the first speed and not at all from the second, m/s.
const BURNOUT_SLIDE_SPEED := 10.0 / VehicleMath.KMH_PER_METRE_PER_SECOND
const BURNOUT_SLIDE_END_SPEED := 20.0 / VehicleMath.KMH_PER_METRE_PER_SECOND

## Slide angle from which holding counts, without and with drift intent, degrees.
const CONTROL_MIN_SLIDE := 20.0
const HOLD_MIN_SLIDE := 8.0
const CONTROL_RISE_TRIGGERED := 3.3
const CONTROL_RISE_UNTRIGGERED := 1.0
const CONTROL_DROP := 4.0
const CONTROL_THROTTLE := 0.3
const LIFT_THROTTLE := 0.15
const BACK_OFF_BRAKE := 0.1
## Steer share that counts as steering with or against the slide.
const CLEAR_STEER := 0.5
const TRIGGERED_INTENT := 0.5

const COUNTER_STEER_FADE_ANGLE := 1.0
## Seconds it lasts after the rear stops sliding.
const COUNTER_STEER_MEMORY := 1.5
## Between heading and travel, degrees: it fades out here, and past the second it is gone.
const SPINNING_ANGLE := 75.0
const BACKWARDS_ANGLE := 90.0
const COUNTER_STEER_LEAD := 0.1

## The slide angle the drift hold steers for, degrees, and how firmly.
const HOLD_SLIDE_ANGLE := 40.0
const HOLD_GAIN := 1.5
const HOLD_LOOK_AHEAD := 0.1

## Slide angles between which the drive is taken back, and what is left, without and with
## drift control.
const DRIFT_HOLD_ANGLE := 45.0
const DRIFT_MAX_ANGLE := 60.0
const DRIFT_DRIVE_FLOOR := 0.2
const CONTROLLED_HOLD_ANGLE := 50.0
const CONTROLLED_MAX_ANGLE := 70.0
const CONTROLLED_DRIVE_FLOOR := 0.35
const DRIFT_LOOK_AHEAD := 0.15

## The handbrake limit fades in between these speeds, m/s ...
const HANDBRAKE_LIMIT_START_SPEED := 50.0 / VehicleMath.KMH_PER_METRE_PER_SECOND
const HANDBRAKE_LIMIT_FULL_SPEED := 80.0 / VehicleMath.KMH_PER_METRE_PER_SECOND
## ... and out between these seconds of holding it: a long pull means the driver wants a spin.
const HANDBRAKE_LIMIT_HOLD_START := 0.8
const HANDBRAKE_LIMIT_HOLD_END := 1.5
const HANDBRAKE_CATCH_ANGLE := 30.0
const HANDBRAKE_LET_GO_BAND := 10.0
const HANDBRAKE_LOOK_AHEAD := 0.2
## Share of a tall vehicle's roll grip from which the handbrake lets go.
const ROLL_HANDBRAKE_FROM := 0.6

var drift_intent := 0.0
var drift_control := 0.0
var counter_steer := 0.0
## Degrees between the vehicle's axis and its travel, and the change per second.
var slide_angle := 0.0
var slide_rate := 0.0
var rear_slide_angle := 0.0
## The rear's slide angle while the driver steers into it, else 0.
var rear_counter_slide := 0.0

var _counter_steer_side := 1.0
var _rear_counter_steered := 0.0
var _handbrake_held := 0.0
var _handbrake_speed := 0.0


func reset_to_standstill() -> void:
	drift_intent = 0.0
	drift_control = 0.0
	counter_steer = 0.0
	slide_angle = 0.0
	slide_rate = 0.0
	_rear_counter_steered = 0.0
	_handbrake_held = 0.0


## planar and rear_planar are the (right, forward) velocities over the ground at the centre of
## mass and the rear axle.
func update(vehicle: RaycastVehicle, planar: Vector2, rear_planar: Vector2, delta: float) -> void:
	var angle := VehicleMath.slide_angle_of(planar)
	slide_rate = (angle - slide_angle) / delta
	slide_angle = angle
	rear_slide_angle = VehicleMath.slide_angle_of(rear_planar)
	_update_drift_intent(vehicle, planar, delta)
	_update_drift_control(vehicle, planar, rear_planar, delta)
	_update_counter_steer(vehicle.steer_input, planar, rear_planar, delta)


## Degrees the wheel limit closes ahead of a slide: unwinding early as it comes back, and
## holding a drift the driver keeps up.
func steer_closing(vehicle: RaycastVehicle, drift_assist: float) -> float:
	var closing := counter_steer * maxf(-slide_rate, 0.0) * COUNTER_STEER_LEAD
	if counter_steer > 0.0 and drift_assist > 0.0:
		var hold := drift_control * drift_assist \
			* VehicleMath.share_between(LIFT_THROTTLE, CONTROL_THROTTLE, vehicle.throttle_input) \
			* VehicleMath.share_between(0.0, vehicle.peak_slip_angle, rear_slide_angle)
		var slide_ahead := slide_angle + HOLD_LOOK_AHEAD * maxf(slide_rate, 0.0)
		closing += counter_steer * hold * HOLD_GAIN * maxf(HOLD_SLIDE_ANGLE - slide_ahead, 0.0)
	return closing


## Share of the counter-steer the steering assist leaves free: all of it once the vehicle
## slides as far as its tires grip.
func free_counter_steer(peak_slip_angle: float) -> float:
	return counter_steer * VehicleMath.share_between(0.5 * peak_slip_angle, peak_slip_angle, maxf(rear_counter_slide, slide_angle))


## The handbrake that is left: it lets go before the slide grows past what counter-steer can
## catch, and before a tall vehicle tips.
func limit_handbrake(vehicle: RaycastVehicle, speed: float, yaw_rate: float, gravity: float, delta: float) -> float:
	var handbrake := vehicle.handbrake_input
	if handbrake <= 0.0:
		_handbrake_held = 0.0
		return 0.0
	if _handbrake_held == 0.0:
		_handbrake_speed = speed
	_handbrake_held += delta
	var drift_assist := vehicle.assists.drift
	if drift_assist > 0.0:
		var strength := drift_assist \
			* VehicleMath.share_between(HANDBRAKE_LIMIT_START_SPEED, HANDBRAKE_LIMIT_FULL_SPEED, _handbrake_speed) \
			* (1.0 - VehicleMath.share_between(HANDBRAKE_LIMIT_HOLD_START, HANDBRAKE_LIMIT_HOLD_END, _handbrake_held))
		var slide := slide_angle + HANDBRAKE_LOOK_AHEAD * maxf(slide_rate, 0.0)
		var let_go := VehicleMath.share_between(HANDBRAKE_CATCH_ANGLE - HANDBRAKE_LET_GO_BAND, HANDBRAKE_CATCH_ANGLE, slide)
		handbrake *= lerpf(1.0, 1.0 - let_go, strength)
	var roll_grip := vehicle.roll_grip()
	if vehicle.assists.steering > 0.0 and roll_grip < INF:
		var lateral := absf(yaw_rate) * speed / (roll_grip * gravity)
		handbrake *= lerpf(1.0, 1.0 - VehicleMath.share_between(ROLL_HANDBRAKE_FROM, 1.0, lateral), vehicle.assists.steering)
	return handbrake


## Share of the drive torque a drift leaves, so full throttle holds the angle instead of
## spinning the vehicle.
func drift_drive(steer: float, planar: Vector2, drift_assist: float) -> float:
	if planar.length_squared() < MIN_SLIDE_SPEED_SQUARED:
		return 1.0
	var slide := slide_angle + DRIFT_LOOK_AHEAD * maxf(slide_rate, 0.0)
	var control := drift_control * drift_assist
	var hold_angle := lerpf(DRIFT_HOLD_ANGLE, CONTROLLED_HOLD_ANGLE, control)
	var max_angle := lerpf(DRIFT_MAX_ANGLE, CONTROLLED_MAX_ANGLE, control)
	var least := lerpf(DRIFT_DRIVE_FLOOR, CONTROLLED_DRIVE_FLOOR, control)
	var share := lerpf(1.0, least, VehicleMath.share_between(hold_angle, max_angle, slide))
	return lerpf(1.0, share, absf(steer) * counter_steer)


func _update_drift_intent(vehicle: RaycastVehicle, planar: Vector2, delta: float) -> void:
	var burnout_slide := vehicle.burnout_input * maxf(vehicle.brake_input,
		VehicleMath.share_between(BURNOUT_SLIDE_END_SPEED, BURNOUT_SLIDE_SPEED, planar.length()))
	var request := maxf(vehicle.handbrake_input, burnout_slide)
	if request > 0.0:
		drift_intent = move_toward(drift_intent, 1.0, DRIFT_INTENT_RISE * request * delta)
		return
	var is_sliding := planar.length_squared() > MIN_SLIDE_SPEED_SQUARED and rear_slide_angle >= vehicle.peak_slip_angle
	if not is_sliding:
		drift_intent = move_toward(drift_intent, 0.0, DRIFT_INTENT_FALL * delta)


func _update_drift_control(vehicle: RaycastVehicle, planar: Vector2, rear_planar: Vector2, delta: float) -> void:
	var min_slide := lerpf(CONTROL_MIN_SLIDE, HOLD_MIN_SLIDE, drift_intent * vehicle.assists.drift)
	var is_sliding := planar.length_squared() > MIN_SLIDE_SPEED_SQUARED and rear_slide_angle >= min_slide
	# Positive while steering the way the rear slides, forwards or backwards.
	var towards_slide := vehicle.steer_input * VehicleMath.side_of(rear_planar.x) * VehicleMath.side_of(rear_planar.y)
	var backs_off := vehicle.brake_input > BACK_OFF_BRAKE or vehicle.throttle_input < LIFT_THROTTLE \
		or (towards_slide < -CLEAR_STEER and slide_rate > 0.0)
	if not is_sliding or backs_off:
		drift_control = move_toward(drift_control, 0.0, CONTROL_DROP * delta)
	elif towards_slide > CLEAR_STEER and vehicle.throttle_input >= CONTROL_THROTTLE:
		var rise := CONTROL_RISE_TRIGGERED if drift_intent > TRIGGERED_INTENT else CONTROL_RISE_UNTRIGGERED
		drift_control = move_toward(drift_control, 1.0, rise * delta)


func _update_counter_steer(steer: float, planar: Vector2, rear_planar: Vector2, delta: float) -> void:
	rear_counter_slide = rear_slide_angle if steer * rear_planar.x * rear_planar.y > 0.0 else 0.0
	var rear_share := VehicleMath.share_between(0.0, COUNTER_STEER_FADE_ANGLE, rear_counter_slide)
	if rear_share > 0.0:
		_counter_steer_side = VehicleMath.side_of(steer)
	_rear_counter_steered = maxf(rear_share, move_toward(_rear_counter_steered, 0.0, delta / COUNTER_STEER_MEMORY))
	var heading := rad_to_deg(atan2(absf(planar.x), planar.y))
	var share := _rear_counter_steered if steer * _counter_steer_side > 0.0 else 0.0
	counter_steer = share * VehicleMath.share_between(BACKWARDS_ANGLE, SPINNING_ANGLE, heading)
