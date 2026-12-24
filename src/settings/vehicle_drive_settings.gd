@icon("res://addons/raycast_vehicle/icons/vehicle_settings.svg")
class_name VehicleDriveSettings
extends Resource

## Base for what turns the wheels: CombustionDriveSettings or ElectricDriveSettings. Extend it
## together with VehicleDrive to add another kind.


## The simulation for these settings.
func create_drive() -> VehicleDrive:
	push_error("%s must override create_drive()." % get_script().resource_path)
	return null


## Makes the drive stronger or weaker over its whole range, for tuning parts.
func scale_torque(_factor: float) -> void:
	pass


## Lightens or loads the turning parts, for tuning parts such as a flywheel.
func scale_inertia(_factor: float) -> void:
	pass


## Most power the drive makes, in kW. For readouts.
func peak_power_kw() -> float:
	return 0.0


## Most torque at the crankshaft or motor shaft, in N·m. For readouts.
func peak_torque() -> float:
	return 0.0
