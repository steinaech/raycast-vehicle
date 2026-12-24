@icon("res://addons/raycast_vehicle/icons/vehicle_settings.svg")
class_name ElectricDriveSettings
extends VehicleDriveSettings

## An electric motor with one fixed reduction.

## At the motor shaft.
@export_range(1.0, 10000.0, 1.0, "suffix:N·m") var max_torque := 300.0
@export_range(0.1, 5000.0, 0.1, "suffix:kW") var max_power_kw := 150.0
## Motor turns per wheel turn.
@export_range(0.1, 50.0, 0.1) var gear_ratio := 9.0
## No torque above it, so it sets the top speed.
@export_range(100.0, 50000.0, 10.0, "suffix:rpm") var max_rpm := 16000.0
## The rotor.
@export_range(0.001, 10.0, 0.001, "suffix:kg·m²") var inertia := 0.05


func create_drive() -> VehicleDrive:
	return ElectricDrive.new(self)


func scale_torque(factor: float) -> void:
	max_torque *= factor
	max_power_kw *= factor


func scale_inertia(factor: float) -> void:
	inertia *= factor


func peak_torque() -> float:
	return max_torque


func peak_power_kw() -> float:
	return max_power_kw
