class_name VehicleMath
extends RefCounted

## Scalar helpers the simulation shares. Godot's lerpf and inverse_lerp do not clamp; these do.

const RAD_PER_SEC_TO_RPM := 60.0 / TAU
const KMH_PER_METRE_PER_SECOND := 3.6


## `from` at weight 0, `to` at weight 1, never beyond either.
static func blend(from: float, to: float, weight: float) -> float:
	return lerpf(from, to, clampf(weight, 0.0, 1.0))


## Where `value` lies between `from` (0) and `to` (1), clamped. Works with from > to too.
static func share_between(from: float, to: float, value: float) -> float:
	if from == to:
		return 0.0
	return clampf((value - from) / (to - from), 0.0, 1.0)


## 1 for zero and above, -1 below. (signf gives 0 at zero.)
static func side_of(value: float) -> float:
	return 1.0 if value >= 0.0 else -1.0


## The value without an assist at strength 0, with it at strength 1.
static func fade(without: float, with_assist: float, strength: float) -> float:
	return with_assist if strength >= 1.0 else blend(without, with_assist, strength)


## Degrees, 0 to 90, between a vehicle's long axis and its travel, forwards or backwards.
## `planar` is (right, forward) velocity.
static func slide_angle_of(planar: Vector2) -> float:
	return rad_to_deg(atan2(absf(planar.x), absf(planar.y)))
