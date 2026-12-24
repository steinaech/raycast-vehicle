@icon("res://addons/raycast_vehicle/icons/vehicle_settings.svg")
class_name VehicleSurface
extends Resource

## What one kind of ground does to a tire.

## Multiplies the tire's grip. 1 is dry asphalt; wet asphalt 0.7, gravel 0.7, packed snow 0.24,
## ice 0.12.
@export_range(0.01, 2.0, 0.01) var grip := 1.0
## Added to the tire's rolling resistance. 0 on hard roads, around 0.15 in deep sand.
@export_range(0.0, 1.0, 0.005) var rolling_resistance := 0.0
