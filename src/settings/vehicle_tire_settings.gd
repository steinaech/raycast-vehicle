@icon("res://addons/raycast_vehicle/icons/vehicle_settings.svg")
class_name VehicleTireSettings
extends Resource

## How one kind of tire grips. Both curves rise to a peak and then fall, which is what lets a
## car break away and be caught again.

## Steps of the table that turns a grip back into the slip that gives it.
const SLIP_TABLE_STEPS := 1024
const QUARTER_TURN_DEGREES := 90.0
const CURVE_MAX_GRIP := 2.0
## Key points of the default curves: slip, grip, slope.
const LONGITUDINAL_KEYS: Array[Vector3] = [
	Vector3(0.0, 0.0, 6.6667), Vector3(0.15, 1.0, 0.0), Vector3(1.0, 0.7, 0.0058)]
const LATERAL_KEYS: Array[Vector3] = [
	Vector3(0.0, 0.0, 15.75), Vector3(0.0667, 1.05, 0.0), Vector3(0.2, 1.0, 0.0), Vector3(1.0, 0.75, 0.0)]

## Multiplies both curves. 1 is a sport tire on dry asphalt, 0.95 touring, 1.2 semi-slick.
@export_range(0.1, 3.0, 0.005) var grip := 1.0
## Multiplies the grip along the tire while the foot brake slows the vehicle. 1 is real, where
## no road car stops much harder than 1 g; more gives arcade brakes. The extra force acts at the
## height of the centre of mass, so it does not tip the vehicle onto its nose. The brakes need
## the torque to use it.
@export_range(1.0, 3.0, 0.05) var braking_grip := 1.0
## Grip along the tire over slip ratio, 0 (rolling) to 1 (locked or spinning on the spot).
@export var longitudinal := curve_from_keys(LONGITUDINAL_KEYS)
## Grip across the tire over slip angle, 0 to 1 = 0 to 90 degrees.
@export var lateral := curve_from_keys(LATERAL_KEYS)

@export_group("Response")
## How far the tire slips before its force along the road follows a change.
@export_range(0.001, 0.5, 0.001, "suffix:m") var longitudinal_relaxation_length := 0.01
## The same, sideways.
@export_range(0.001, 0.5, 0.001, "suffix:m") var lateral_relaxation_length := 0.007
## Rolling resistance as a share of the load. Car tires on asphalt: 0.01 to 0.015.
@export_range(0.0, 0.2, 0.001) var rolling_resistance := 0.012

## Read from the curves by prepare().
var longitudinal_peak := 1.0
var longitudinal_peak_slip := 1.0
var lateral_peak := 1.0
var lateral_peak_angle_degrees := 1.0

var _slip_table := PackedFloat32Array()


static func curve_from_keys(keys: Array[Vector3]) -> Curve:
	var curve := Curve.new()
	curve.max_value = CURVE_MAX_GRIP
	for key in keys:
		curve.add_point(Vector2(key.x, key.y), key.z, key.z)
	return curve


## Reads the peaks and fills the slip table. The vehicle calls this when it takes settings.
func prepare() -> void:
	var longitudinal_top := peak_of(longitudinal)
	longitudinal_peak_slip = longitudinal_top.x
	longitudinal_peak = longitudinal_top.y
	var lateral_top := peak_of(lateral)
	lateral_peak_angle_degrees = lateral_top.x * QUARTER_TURN_DEGREES
	lateral_peak = lateral_top.y
	_slip_table.resize(SLIP_TABLE_STEPS + 1)
	for step in _slip_table.size():
		_slip_table[step] = longitudinal.sample(longitudinal_peak_slip * step / SLIP_TABLE_STEPS)


## The slip at which the longitudinal curve gives `curve_grip` on its rise; the peak slip for
## anything above the peak.
func slip_at_grip(curve_grip: float) -> float:
	var step := mini(_slip_table.bsearch(curve_grip), SLIP_TABLE_STEPS)
	return longitudinal_peak_slip * step / SLIP_TABLE_STEPS


## The highest point of a curve.
static func peak_of(curve: Curve) -> Vector2:
	var top := curve.get_point_position(0)
	for index in curve.point_count:
		var point := curve.get_point_position(index)
		if point.y > top.y:
			top = point
	return top
