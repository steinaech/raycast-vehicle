class_name VehicleTiltLimit
extends RefCounted

## Keeps a rigid body from tilting past an angle, like a joint limit between the body and the
## ground. Well inside the limit it does nothing. Close to it, only the part of the spin that
## would tip the body over is taken away; turning on the spot, sliding and falling stay free.

## Seconds the body would need to reach the limit at the fastest tilting it is still allowed.
## Must be longer than a physics step.
const APPROACH_TIME := 0.1
## A body already past the limit is brought back this fast, rad/s.
const RIGHTING_SPEED := 2.0


## Call once per physics step, after the step's forces. `max_tilt` is in radians.
static func hold(body: RigidBody3D, ground_up: Vector3, max_tilt: float) -> void:
	var body_up := body.global_basis.y.normalized()
	var tilt := ground_up.angle_to(body_up)
	var tilt_axis := ground_up.cross(body_up)
	if tilt_axis.is_zero_approx():
		if tilt < max_tilt:
			return
		# Exactly on its roof every direction leads back up; roll over the side.
		tilt_axis = body.global_basis.z
	tilt_axis = tilt_axis.normalized()
	var allowed_speed := maxf((max_tilt - tilt) / APPROACH_TIME, -RIGHTING_SPEED)
	var excess_speed := body.angular_velocity.dot(tilt_axis) - allowed_speed
	if excess_speed > 0.0:
		body.angular_velocity -= tilt_axis * excess_speed
