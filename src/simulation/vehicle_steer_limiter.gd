class_name VehicleSteerLimiter
extends RefCounted

## The steering assist on the driver's input: no tighter turn than the tires can hold, a quick
## turn-in that eases off in time, and for a tall vehicle no turn that would tip it.

## Share of the grip limit a quick correction may ask for, and the most a held one may.
const BASE_REACH := 0.7
const MAX_REACH := 1.2
## Per second: while steer is held past the limit, back again, and following a sliding rear.
const REACH_GROWTH := 1.5
const REACH_DECAY := 0.5
const REACH_BACK := 1.5
## Rear slip as a share of its peak: grip to spare up to the first, no room from the second.
const REAR_GRIP := 0.5
const REAR_SLIDING := 1.1
## How strongly the wheels lead the turn the vehicle is already making.
const LEAD := 2.0
const MIN_LEAD_SPEED := 3.0
const MIN_SPEED_SQUARED := 1.0
## Share of the rollover threshold a tall vehicle's turn may ask for.
const ROLL_MARGIN := 0.8

## Lateral g a tall vehicle may turn with. INF for one that slides before it tips.
var roll_grip := INF

var _reach := BASE_REACH


func configure(settings: VehicleSettings) -> void:
	var threshold := settings.rollover_threshold()
	roll_grip = ROLL_MARGIN * threshold if threshold < settings.weakest_lateral_grip() else INF


func reset_to_standstill() -> void:
	_reach = BASE_REACH


## planar is the (right, forward) velocity over the ground and yaw_rate is positive turning
## right. rear_slip is the rear's slip angle over its peak. The limit lets go by drift_intent
## and counter_steer, both 0 to 1.
func limit(steer: float, planar: Vector2, yaw_rate: float, rear_slip: float, min_turn_radius: float,
		grip_acceleration: float, gravity: float, drift_intent: float, counter_steer: float, delta: float) -> float:
	var speed_squared := maxf(planar.length_squared(), MIN_SPEED_SQUARED)
	var grip_steer := grip_acceleration * min_turn_radius / speed_squared
	_update_reach(steer, grip_steer, rear_slip, delta)
	var limited := clampf(steer, -_reach * grip_steer, _reach * grip_steer)
	if planar.y > MIN_LEAD_SPEED:
		var yawing_steer := yaw_rate * min_turn_radius / planar.y
		limited = clampf(limited + LEAD * (limited - yawing_steer), minf(steer, 0.0), maxf(steer, 0.0))
	limited = lerpf(limited, steer, counter_steer)
	limited = lerpf(limited, steer, drift_intent)
	var roll_steer := roll_grip * gravity * min_turn_radius / speed_squared
	return clampf(limited, -roll_steer, roll_steer)


func _update_reach(steer: float, grip_steer: float, rear_slip: float, delta: float) -> void:
	var room := VehicleMath.blend(MAX_REACH, BASE_REACH, VehicleMath.share_between(REAR_GRIP, REAR_SLIDING, rear_slip))
	var target := room if absf(steer) > _reach * grip_steer else BASE_REACH
	var rate := REACH_DECAY
	if target > _reach:
		rate = REACH_GROWTH
	elif room < _reach:
		rate = REACH_BACK
	_reach = clampf(move_toward(_reach, target, rate * delta), BASE_REACH, MAX_REACH)
