@icon("res://addons/raycast_vehicle/icons/vehicle_settings.svg")
class_name VehicleSurfaceProvider
extends Resource

## Tells a wheel what it stands on. Extend it to read your own terrain, materials or weather,
## and give it to RaycastVehicle.surface_provider. Without one, all ground is dry asphalt.


## Called for every grounded wheel in every physics step. Set wheel.surface_id,
## wheel.surface_grip and wheel.surface_rolling_resistance; all three are at their asphalt
## defaults on entry.
func apply_to(_wheel: RaycastWheel, _collider: Object, _point: Vector3) -> void:
	pass
