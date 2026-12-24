@icon("res://addons/raycast_vehicle/icons/vehicle_settings.svg")
class_name GroupSurfaceProvider
extends VehicleSurfaceProvider

## Picks the surface from the groups of the collider: put a StaticBody3D in the group "Ice"
## and list a VehicleSurface under "Ice" here.

@export var surfaces: Dictionary[StringName, VehicleSurface] = {}


func apply_to(wheel: RaycastWheel, collider: Object, _point: Vector3) -> void:
	var node := collider as Node
	if not node:
		return
	for group in node.get_groups():
		var surface: VehicleSurface = surfaces.get(group)
		if surface:
			wheel.surface_id = group
			wheel.surface_grip = surface.grip
			wheel.surface_rolling_resistance = surface.rolling_resistance
			return
