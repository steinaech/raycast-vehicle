@icon("res://addons/raycast_vehicle/icons/vehicle_settings.svg")
class_name EngineSoundSettings
extends Resource

## What an engine is made of, for VehicleEngineSound to work its sound out from. Nothing here
## changes how the vehicle drives. The rev range comes from the CombustionDriveSettings that
## holds this. Loudness evens itself out between engines.
##
## The engine model is from Firing Order by Meenic (MIT),
## https://github.com/Meenic/firing-order

enum Cycle { FOUR_STROKE, TWO_STROKE, ROTARY }
enum Charger { NONE, TURBO, ROOTS }
enum ReliefValve { NONE, BLOW_OFF, FLUTTER }

@export_group("Engine")
@export var cycle := Cycle.FOUR_STROKE
## A rotary counts one chamber per rotor.
@export_range(0.05, 50.0, 0.005, "suffix:L") var displacement := 2.0
## Crank degrees at which each cylinder fires, over a cycle of 720 (two-stroke 360, rotary
## 1080). Uneven gaps make a burble. A rotary lists three faces per rotor.
@export var firing_angles := PackedFloat64Array([0.0, 180.0, 360.0, 540.0])
## Exhaust bank of each cylinder, from 0. A shorter list repeats. Each bank has its own
## exhaust to its own tip.
@export var cylinder_banks := PackedInt32Array([0])
## Bore divided by stroke.
@export_range(0.3, 4.0, 0.01) var bore_stroke_ratio := 1.0
@export_range(4.0, 25.0, 0.1) var compression_ratio := 10.5
## Connecting rod length divided by stroke.
@export_range(1.0, 4.0, 0.05) var rod_ratio := 1.7
## Crankshaft and flywheel. Sets how quickly the note rises and falls.
@export_range(0.001, 20.0, 0.001, "suffix:kg·m²") var flywheel_inertia := 0.12
## Size of the valves and the throttle. 1 is a normal road engine.
@export_range(0.3, 3.0, 0.01) var breathing := 1.0
@export_range(0.3, 3.0, 0.01) var friction := 1.0
@export var diesel := false
## The camshaft drives the injectors, which knock. For diesels such as the 1.9 TDI.
@export var pump_injectors := false

@export_group("Valve Timing")
## Crank degrees after the cylinder fires. A two-stroke uses the two opening angles only.
@export_range(60.0, 180.0, 1.0, "suffix:°") var exhaust_opens := 128.0
@export_range(330.0, 420.0, 1.0, "suffix:°") var exhaust_closes := 374.0
@export_range(90.0, 390.0, 1.0, "suffix:°") var intake_opens := 346.0
@export_range(540.0, 640.0, 1.0, "suffix:°") var intake_closes := 588.0

@export_group("Combustion")
## How much one burn differs from the next. More makes a rougher idle.
@export_range(0.0, 0.5, 0.005) var burn_variation := 0.03
@export_range(20.0, 90.0, 1.0, "suffix:°") var burn_duration := 52.0

@export_group("Exhaust")
## From each cylinder to the collector. A shorter list repeats. Unequal lengths rumble.
@export var header_lengths := PackedFloat64Array([0.6, 0.64, 0.62, 0.66])
## Header each cylinder uses, from 0, when some share one. Empty gives each its own.
@export var shared_headers := PackedInt32Array()
@export_range(0.01, 0.15, 0.001, "suffix:m") var header_diameter := 0.042
## From the collector to the tip, the same for every bank.
@export var exhaust_sections: Array[EngineExhaustSection] = [EngineExhaustSection.new()]
## The banks join after this section, from 0. -1 keeps them apart.
@export_range(-1, 10) var crossover_section := -1
## How much of the sound crosses over there.
@export_range(0.0, 1.0, 0.01) var crossover_share := 0.0
## How far loud waves steepen into a rasp.
@export_range(0.0, 2.0, 0.05) var rasp := 1.0
@export_range(0.0, 3.0, 0.05) var hiss := 1.0
## Pops and bangs after lifting off.
@export_range(0.0, 1.0, 0.05) var crackle := 0.0
## Open headers let all the hiss through at full throttle.
@export_range(0.0, 1.0, 0.05) var open_headers := 0.0
## Air between the exhaust and the listener dulls notes above this.
@export_range(500.0, 20000.0, 100.0, "suffix:Hz") var air_damping_frequency := 11000.0

@export_group("Intake")
@export_range(0.05, 1.0, 0.01, "suffix:m") var runner_length := 0.32
@export_range(0.1, 30.0, 0.1, "suffix:L") var plenum_volume := 3.0
@export_range(0.05, 2.0, 0.01, "suffix:m") var duct_length := 0.45

@export_group("Turbo or Supercharger")
@export var charger := Charger.NONE
@export_range(0.0, 3.0, 0.05, "suffix:bar") var boost := 0.0
## A big turbo spools slower and whistles lower. 1 is a middling one.
@export_range(0.2, 4.0, 0.05) var turbo_size := 1.0
@export_range(0.0, 3.0, 0.05) var whistle := 1.0
## What the turbo does when you lift off: nothing, a sneeze, or "stu-tu-tu".
@export var relief_valve := ReliefValve.NONE

@export_group("Mix")
@export_range(0.0, 2.0, 0.01) var exhaust_level := 1.0
@export_range(0.0, 2.0, 0.01) var intake_level := 0.35
## Valve train, combustion knock and the ringing block.
@export_range(0.0, 2.0, 0.01) var mechanical_level := 0.18
## Straight-cut gears, for race cars.
@export_range(0.0, 2.0, 0.05) var gear_whine := 0.0
## Three notes the block rings at, in Hz.
@export var block_resonances := Vector3(850.0, 1900.0, 3600.0)
## Keeps the hiss even at any load.
@export var steady_hiss := false

@export_group("Driver")
## Seconds the foot lifts for a gear change. Below 0.1 is a quick-shift that only cuts the
## spark; 0 is an automatic that keeps pulling.
@export_range(0.0, 1.0, 0.005, "suffix:s") var shift_time := 0.22
## Seconds to push the pedal right down.
@export_range(0.02, 2.0, 0.01, "suffix:s") var pedal_time := 0.2

@export_group("Oddities")
@export var propeller := false
## Propeller turns per crank turn.
@export_range(0.1, 2.0, 0.0001) var propeller_ratio := 1.0
@export_range(2, 8) var propeller_blades := 3
@export_range(0.0, 2.0, 0.05) var propeller_level := 0.5
## The exhaust is one loose flap. It sounds like you think it does.
@export var loose_flap := false
