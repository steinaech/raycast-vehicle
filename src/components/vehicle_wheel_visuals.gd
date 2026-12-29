@icon("res://addons/raycast_vehicle/icons/raycast_vehicle.svg")
class_name VehicleWheelVisuals
extends Node

## Moves wheel models with a RaycastVehicle's wheels: suspension, steering, camber and roll.
## Runs once per frame and never writes to the physics.

## Degrees per second. Keys set the physics angle at once; on screen the wheel turns as if
## steered by hand.
const VISUAL_STEER_SPEED := 200.0

@export var vehicle: RaycastVehicle
## One node per wheel with its origin at the wheel centre: front left, front right, then the
## next axle back.
@export var wheel_nodes: Array[Node3D] = []:
	set(value):
		wheel_nodes = value
		_remember_rest()
## Further from the camera than this the wheels stop turning and springing, which saves time
## with many vehicles. 0 keeps them going at any distance.
@export_range(0.0, 500.0, 1.0, "suffix:m") var detail_distance := 0.0

@export_group("Camber")
## Degrees with the spring fully compressed and fully extended. Positive leans the top out.
@export_range(-15.0, 15.0, 0.5) var bump_camber := -4.0
@export_range(-15.0, 15.0, 0.5) var droop_camber := 2.0

var _rest_bases: Array[Basis] = []
var _spin_angles := PackedFloat32Array()
var _steer_angles := PackedFloat32Array()


func _process(delta: float) -> void:
	if not vehicle or _is_too_far():
		return
	var body_pose := vehicle.global_transform
	for index in mini(wheel_nodes.size(), vehicle.wheels.size()):
		_place_wheel(index, body_pose, delta)


func _is_too_far() -> bool:
	if detail_distance <= 0.0:
		return false
	var camera := get_viewport().get_camera_3d()
	return camera != null and camera.global_position.distance_squared_to(vehicle.global_position) > detail_distance * detail_distance


## Roll last, about the steered and tilted axle; otherwise the wheel tumbles.
func _place_wheel(index: int, body_pose: Transform3D, delta: float) -> void:
	var wheel := vehicle.wheels[index]
	_spin_angles[index] = wrapf(_spin_angles[index] + wheel.shown_angular_velocity * delta, -PI, PI)
	_steer_angles[index] = move_toward(_steer_angles[index], wheel.steer_angle, VISUAL_STEER_SPEED * delta)
	var camber := VehicleMath.blend(bump_camber, droop_camber, wheel.spring_length / wheel.settings.suspension_travel)
	var turned := Basis(Vector3.UP, -deg_to_rad(_steer_angles[index])) \
		* Basis(Vector3.BACK, -wheel.side * deg_to_rad(camber)) \
		* Basis(Vector3.RIGHT, -_spin_angles[index])
	var centre := wheel.position + Vector3.DOWN * wheel.spring_length
	wheel_nodes[index].global_transform = body_pose * Transform3D(turned * _rest_bases[index], centre)


func _remember_rest() -> void:
	_rest_bases.clear()
	for node in wheel_nodes:
		_rest_bases.append(node.basis if node else Basis.IDENTITY)
		if node:
			# Placed every frame, relative to a body that the engine already smooths.
			node.physics_interpolation_mode = Node.PHYSICS_INTERPOLATION_MODE_OFF
	_spin_angles.resize(wheel_nodes.size())
	_steer_angles.resize(wheel_nodes.size())
