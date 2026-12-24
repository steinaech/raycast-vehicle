@icon("res://addons/raycast_vehicle/icons/vehicle_settings.svg")
class_name EngineExhaustSection
extends Resource

## One length of pipe or one muffler in an EngineSoundSettings exhaust. A muffler is a short,
## wide section that damps a lot.

@export_range(0.01, 10.0, 0.01, "suffix:m") var length := 1.5
@export_range(0.01, 0.5, 0.001, "suffix:m") var diameter := 0.06
## Notes above this are lost on the way through. About 2500 for a quiet muffler, 12000 for an
## open pipe.
@export_range(500.0, 20000.0, 100.0, "suffix:Hz") var damping_frequency := 8000.0
## Share of the pressure wave that comes out at the other end.
@export_range(0.5, 1.0, 0.01) var passed_share := 0.97
