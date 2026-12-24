@icon("res://addons/raycast_vehicle/icons/vehicle_settings.svg")
class_name VehicleAxleSettings
extends Resource

## One axle: where it sits, its two wheels, springs, and its share of drive and brakes.

@export_group("Placement")
## Metres ahead of the body's origin (towards -Z). Negative is behind it.
@export_range(-20.0, 20.0, 0.005, "suffix:m") var position := 0.0
## Distance between the two wheel centres.
@export_range(0.1, 6.0, 0.005, "suffix:m") var track_width := 1.48
## Height of the suspension mount in body space. The wheel hangs up to the travel below it.
@export_range(0.05, 5.0, 0.005, "suffix:m") var mount_height := 0.67

@export_group("Wheels")
@export_range(0.05, 3.0, 0.005, "suffix:m") var wheel_radius := 0.35
## Sets how quickly a wheel spins up and locks.
@export_range(0.5, 500.0, 0.5, "suffix:kg") var wheel_mass := 20.0
@export var tire: VehicleTireSettings

@export_group("Suspension")
@export_range(0.02, 2.0, 0.005, "suffix:m") var suspension_travel := 0.4
## Start with twice the wheel's share of the weight divided by the travel.
@export_range(100.0, 1000000.0, 10.0, "suffix:N/m") var spring_rate := 30672.0
## Start between a twentieth and a tenth of the spring rate.
@export_range(0.0, 100000.0, 10.0, "suffix:N·s/m") var damper_rate := 3067.0
## Moves load from the compressed to the extended wheel, so the body leans less. 0 is off.
@export_range(0.0, 500000.0, 100.0, "suffix:N/m") var anti_roll_rate := 0.0

@export_group("Drive and Brakes")
## Share of the drive torque, normalised over all axles. 0 is not driven.
@export_range(0.0, 1.0, 0.01) var drive_share := 0.0
## Share of the drive torque the limited-slip clutches can move to the slower wheel. 0 is an
## open differential.
@export_range(0.0, 1.0, 0.01) var limited_slip := 0.0
## Share of the vehicle's max brake torque.
@export_range(0.0, 1.0, 0.01) var brake_share := 1.0
## Share of the vehicle's max handbrake torque.
@export_range(0.0, 1.0, 0.01) var handbrake_share := 0.0


## kg·m² of one wheel, as a solid disc.
func wheel_inertia() -> float:
	return 0.5 * wheel_mass * wheel_radius * wheel_radius
