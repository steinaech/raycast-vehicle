@icon("res://addons/raycast_vehicle/icons/raycast_vehicle.svg")
class_name VehicleEngineSound
extends AudioStreamPlayer3D

## The engine of a RaycastVehicle, simulated live from the EngineSoundSettings in its
## CombustionDriveSettings. No samples: every firing stroke, pipe and turbo is worked out on
## the audio thread, following the vehicle's rpm and throttle. Never writes to the physics.
##
## Every vehicle can have one. A simulated engine takes 4 to 15% of a CPU core, so only the
## nearest to the listener sound at once (max_sounding), none beyond max_distance if that is
## set. Silent, with a warning, where the add-on has no built library.
##
## The engine model is from Firing Order by Meenic (MIT), https://github.com/Meenic/firing-order

enum ListeningPosition { OUTSIDE, ENGINE_BAY, CABIN }

## From the library in bin/. Looked up by name so the add-on still loads without it.
const STREAM_CLASS := &"EngineSoundStream"
const NO_TASK := -1
## Milliseconds between two looks at which engines are nearest.
const RANKING_INTERVAL := 200
## An engine that sounds counts as this much nearer, so two do not take turns.
const STAY_FACTOR := 0.8

## Engines that sound at once, of all vehicles together.
static var max_sounding := 6

static var _all: Array[VehicleEngineSound] = []
static var _next_ranking := 0
static var _has_warned := false

@export var vehicle: RaycastVehicle
@export var listening_position := ListeningPosition.OUTSIDE:
	set(value):
		listening_position = value
		if _engine:
			_engine.call(&"set_listening_position", value)

## Near enough to be simulated.
var is_sounding := false

var _engine: AudioStream
var _build_task := NO_TASK
## The settings changed while the last engine was still being built.
var _needs_build := false


func _enter_tree() -> void:
	_all.append(self)


func _ready() -> void:
	if not ClassDB.can_instantiate(STREAM_CLASS):
		_all.erase(self)
		set_process(false)
		if not _has_warned:
			_has_warned = true
			push_warning("Engines are silent: Raycast Vehicle has no engine sound library for this platform. See addons/raycast_vehicle/native/README.md.")
		return
	_engine = ClassDB.instantiate(STREAM_CLASS)
	listening_position = listening_position
	stream = _engine
	if vehicle:
		vehicle.settings_applied.connect(_on_settings_applied)


func _exit_tree() -> void:
	_all.erase(self)
	is_sounding = false
	_finish_build()


func _process(_delta: float) -> void:
	_choose_nearest(get_viewport())
	if not is_sounding:
		return
	_build_if_needed()
	_follow_vehicle()


## Whichever engine comes first in a frame ranks them all.
static func _choose_nearest(viewport: Viewport) -> void:
	var now := Time.get_ticks_msec()
	if now < _next_ranking:
		return
	_next_ranking = now + RANKING_INTERVAL
	var listener: Node3D = viewport.get_audio_listener_3d()
	if not listener:
		listener = viewport.get_camera_3d()
	if not listener:
		return
	var nearest: Array[VehicleEngineSound] = []
	var distances := {}
	for engine in _all:
		var distance := engine.global_position.distance_to(listener.global_position)
		if engine._can_be_heard(distance):
			distances[engine] = distance * STAY_FACTOR if engine.is_sounding else distance
			nearest.append(engine)
	nearest.sort_custom(func(a: VehicleEngineSound, b: VehicleEngineSound) -> bool: return distances[a] < distances[b])
	nearest.resize(mini(nearest.size(), max_sounding))
	for engine in _all:
		engine._set_sounding(nearest.has(engine))


func _can_be_heard(distance: float) -> bool:
	return vehicle != null and can_process() and is_visible_in_tree() and _combustion_settings() != null \
		and (max_distance <= 0.0 or distance < max_distance)


func _set_sounding(on: bool) -> void:
	if on == is_sounding:
		return
	is_sounding = on
	if not on:
		stop()
		return
	_read_settings()
	_follow_vehicle()
	play()


func _on_settings_applied() -> void:
	if is_sounding:
		_read_settings()


## The engine to sound like, or null for silence.
func _combustion_settings() -> CombustionDriveSettings:
	var settings := vehicle.settings.drive as CombustionDriveSettings if vehicle.settings else null
	return settings if settings and settings.sound else null


func _read_settings() -> void:
	var settings := _combustion_settings()
	if settings and _engine.call(&"configure", settings.sound, settings.idle_rpm, settings.limiter_rpm()):
		_needs_build = true


## Building takes about a tenth of a second, so it happens on a worker thread. The old engine
## plays until the new one is ready.
func _build_if_needed() -> void:
	if _build_task != NO_TASK and WorkerThreadPool.is_task_completed(_build_task):
		_finish_build()
	if _needs_build and _build_task == NO_TASK:
		_needs_build = false
		_build_task = WorkerThreadPool.add_task(Callable(_engine, &"prepare"), false, "Build engine sound")


func _finish_build() -> void:
	if _build_task != NO_TASK:
		WorkerThreadPool.wait_for_task_completion(_build_task)
		_build_task = NO_TASK


func _follow_vehicle() -> void:
	var settings := _combustion_settings()
	if not settings or not vehicle.drive:
		return
	_engine.call(&"update", vehicle.drive_enabled, vehicle.rpm(), vehicle.drive.throttle, vehicle.gear(),
		absf(vehicle.speed_forward), settings.top_gear_share(vehicle.gear()))
