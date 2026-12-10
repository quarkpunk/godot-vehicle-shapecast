extends Node

@export var vehicle: Vehicle

func _signals_test() -> void:
	vehicle.airborne.connect(_on_airbone)
	vehicle.moving.connect(_on_moving)
	for wheel in vehicle.get_children():
		if wheel is Wheel:
			wheel.impact.connect(_on_impact)
			wheel.grounded.connect(_on_grounded_changed)

func _ready() -> void:
	if not vehicle:
		print("vehicle: not found Vehicle node")
		queue_free()
		return
	_signals_test()

func _physics_process(_delta: float) -> void:
	vehicle.set_steer_input(Input.get_axis("Right", "Left"))
	vehicle.set_throttle_input(Input.get_axis("Backward", "Throttle"))
	vehicle.set_brake_input(Input.is_action_pressed("Brake"))

func _on_airbone(value):
	if value: print("[vehicle] in AIR")
	else: print("[vehicle] on GROUND")

func _on_moving(value):
	if value: print("[vehicle] move")
	else: print("[vehicle] stop")

func _on_impact(point, strength):
	if strength >= 0.9:
		print("[wheel] impact LARGE")
		return
	if strength >= 0.8:
		print("[wheel] impact MEDIUM")
		return
	if strength >= 0.7:
		print("[wheel] impact LOW")
		return

func _on_grounded_changed(value):
	# Wheel changed
	# print("[signal] grounded: ", value)
	pass
