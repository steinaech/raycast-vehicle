@icon("res://addons/raycast_vehicle/icons/vehicle_settings.svg")
class_name CombustionDriveSettings
extends VehicleDriveSettings

## An engine with an automatic gearbox. The defaults are a 3.0 litre straight six with a
## five-speed.

const WATTS_PER_KILOWATT := 1000.0
const POWER_SAMPLES := 64
const CURVE_MAX_SHARE := 1.2
## Key points of the default torque curve: rev range, torque share, slope.
const TORQUE_KEYS: Array[Vector3] = [
	Vector3(0.0, 0.6, 1.5), Vector3(0.42, 1.0, 0.0), Vector3(0.81, 0.95, -0.3),
	Vector3(0.97, 0.9, -0.5), Vector3(1.0, 0.0, -30.0)]

@export_group("Engine")
## At the peak of the torque curve, at the crankshaft.
@export_range(1.0, 10000.0, 1.0, "suffix:N·m") var max_torque := 320.0
## Torque share over the rev range, 0 = idle, 1 = max rpm.
@export var torque_curve := _default_torque_curve()
@export_range(200.0, 5000.0, 10.0, "suffix:rpm") var idle_rpm := 1000.0
@export_range(1000.0, 20000.0, 10.0, "suffix:rpm") var max_rpm := 7200.0
## Drag of the closed throttle near max rpm.
@export_range(0.0, 1000.0, 1.0, "suffix:N·m") var engine_brake_torque := 60.0
## Crankshaft, flywheel and gearbox, at the crankshaft.
@export_range(0.01, 10.0, 0.01, "suffix:kg·m²") var inertia := 0.2

@export_group("Gearbox")
## Forward gears from first.
@export var gear_ratios: Array[float] = [4.2, 2.49, 1.66, 1.24, 1.0]
@export_range(0.1, 20.0, 0.01) var reverse_ratio := 3.8
@export_range(0.1, 20.0, 0.001) var final_drive_ratio := 3.556
## At road speed, so wheelspin does not shift up.
@export_range(500.0, 20000.0, 10.0, "suffix:rpm") var shift_up_rpm := 6500.0
## Keep it well below shift_up_rpm divided by the widest step between two gears.
@export_range(500.0, 20000.0, 10.0, "suffix:rpm") var shift_down_rpm := 3000.0

@export_group("Sound")
## What the engine sounds like through a VehicleEngineSound. Does not change the driving.
@export var sound: EngineSoundSettings


static func _default_torque_curve() -> Curve:
	var curve := VehicleTireSettings.curve_from_keys(TORQUE_KEYS)
	curve.max_value = CURVE_MAX_SHARE
	return curve


## rpm at which the rev limiter starts to cut in.
func limiter_rpm() -> float:
	return max_rpm - CombustionDrive.LIMITER_BAND


## How fast the wheels turn for the engine's speed in a gear, as a share of top gear.
func top_gear_share(gear: int) -> float:
	var ratio := reverse_ratio if gear < 0 else gear_ratios[clampi(gear, 1, gear_ratios.size()) - 1]
	return gear_ratios[-1] / ratio


func create_drive() -> VehicleDrive:
	return CombustionDrive.new(self)


func scale_torque(factor: float) -> void:
	max_torque *= factor


func scale_inertia(factor: float) -> void:
	inertia *= factor


func peak_torque() -> float:
	return max_torque


func peak_power_kw() -> float:
	var best := 0.0
	for sample in POWER_SAMPLES + 1:
		var share := float(sample) / POWER_SAMPLES
		var shaft_speed := lerpf(idle_rpm, max_rpm, share) / VehicleMath.RAD_PER_SEC_TO_RPM
		best = maxf(best, torque_curve.sample(share) * max_torque * shaft_speed)
	return best / WATTS_PER_KILOWATT
