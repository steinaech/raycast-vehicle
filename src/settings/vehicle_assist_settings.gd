@icon("res://addons/raycast_vehicle/icons/vehicle_settings.svg")
class_name VehicleAssistSettings
extends Resource

## How much the driving assists help, each from 0 (off) to 1 (full). An assist only ever takes
## something away (steering, drive, brake); none adds a force of its own.

## Asks the front wheels for no more turn than the tires can hold. Counter-steer stays free.
@export_range(0.0, 1.0, 0.01) var steering := 1.0
## Holds the drive at the tires' peak and brakes a single spinning wheel.
@export_range(0.0, 1.0, 0.01) var traction := 1.0
## Makes a handbrake pull a drift rather than a spin, and helps hold it with counter-steer
## and throttle.
@export_range(0.0, 1.0, 0.01) var drift := 1.0
## Anti-lock brakes that also leave the rear grip for cornering.
@export_range(0.0, 1.0, 0.01) var brakes := 1.0
