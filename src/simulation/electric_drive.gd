class_name ElectricDrive
extends VehicleDrive

## An electric motor behind one fixed ratio: full torque from a standstill, then limited by
## power. Over the vehicle's speed limit it brakes.

const WATTS_PER_KILOWATT := 1000.0
## Avoids dividing the power by zero at a standstill, rad/s.
const MIN_MOTOR_SPEED := 1.0
## km/h over the speed limit at which the motor brakes with all it has.
const LIMIT_HOLD_BAND := 1.0
const REVERSE_READOUT_SPEED := 0.5

var settings: ElectricDriveSettings


func _init(drive_settings: ElectricDriveSettings) -> void:
	settings = drive_settings


func accept(new_settings: VehicleDriveSettings) -> bool:
	if new_settings is not ElectricDriveSettings:
		return false
	settings = new_settings
	return true


func driveline_inertia() -> float:
	return settings.inertia * settings.gear_ratio * settings.gear_ratio


func simulate(vehicle: RaycastVehicle, _delta: float) -> float:
	rpm = _motor_speed(vehicle) * VehicleMath.RAD_PER_SEC_TO_RPM
	throttle = absf(vehicle.throttle_input)
	gear = REVERSE_GEAR if vehicle.travel_speed < -REVERSE_READOUT_SPEED else 1
	var available := available_torque(vehicle)
	var pull := vehicle.throttle_input * available if rpm < settings.max_rpm else 0.0
	return _hold_speed_limit(vehicle, pull, available)


func available_torque(vehicle: RaycastVehicle) -> float:
	var power_limit := settings.max_power_kw * WATTS_PER_KILOWATT / maxf(_motor_speed(vehicle), MIN_MOTOR_SPEED)
	return minf(settings.max_torque, power_limit) * settings.gear_ratio * vehicle.drive_torque_scale


## rad/s
func _motor_speed(vehicle: RaycastVehicle) -> float:
	return absf(vehicle.driven_turning_speed()) * settings.gear_ratio


func _hold_speed_limit(vehicle: RaycastVehicle, pull: float, available: float) -> float:
	var limit := vehicle.settings.speed_limit_kmh
	var speed_kmh := absf(vehicle.speed_forward) * VehicleMath.KMH_PER_METRE_PER_SECOND
	if limit <= 0.0 or speed_kmh <= limit:
		return pull
	var along := signf(vehicle.speed_forward)
	var hold := -clampf((speed_kmh - limit) / LIMIT_HOLD_BAND, 0.0, 1.0) * available
	return along * minf(pull * along, hold)
