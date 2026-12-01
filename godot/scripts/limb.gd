class_name Limb
extends Node2D

var midjoint: Vector2
var end_effector: Vector2
var target: Vector2

enum Solver { INTERSECTION_OF_CIRCLES, LAW_OF_COSINES }
enum Reachability { REACHABLE, INVALID_LIMB_LENGTH, ZERO_DISTANCE, TOO_FAR, TOO_CLOSE }

@export_group("Inverse Kinematics")
@export var use_native_result: bool = true
@export var solver: Solver
@export var upper_length: float = 100
@export var lower_length: float = 100
@export var flip_orientation: bool = false

@export_group("Drawing")
@export var line_color: Color = Color.WHITE
@export var line_width: float = 7.0
@export var joint_radius: float = 20.0
@export var joint_color: Color = Color.WHITE
@export var target_radius: float = 15.0
@export var target_color: Color = Color.YELLOW

signal timings_recorded(
	circles_usec: float, cosines_usec: float, native_circles_ns: float, native_cosines_ns: float
)

const BENCHMARK_CALLS := 100
const NATIVE_BENCHMARK_CALLS := 4096
var native_solver: RefCounted
var native_bridge_usec := 0
var last_reachability: Reachability
var pose_difference := 0.0
var _benchmark_frame := 0

func _ready() -> void:
	if ClassDB.class_exists("NativeIK"):
		native_solver = ClassDB.instantiate("NativeIK")
	else:
		push_warning("NativeIK unavailable. Run godot/native/build.sh and restart Godot.")


# Both solvers live in one function: GDScript calls are expensive, so checking
# reachability inline instead of in a helper saves ~25% per solve. Squares use
# x * x because x ** 2 goes through pow().
func _solve(method: Solver) -> Reachability:
	var r := upper_length
	var R := lower_length

	if not (r > 0.0 and R > 0.0):  # written so NaN fails too
		return Reachability.INVALID_LIMB_LENGTH

	var u := target
	var n := u.length_squared()

	# With both lengths > 0, r + R + n is finite exactly when all three are:
	# one check for inf lengths and a NaN/inf/overflowing |u|^2.
	var radii_sum := r + R
	if not (radii_sum + n < INF):
		return Reachability.INVALID_LIMB_LENGTH

	if n == 0.0:
		return Reachability.ZERO_DISTANCE

	if n > radii_sum * radii_sum:
		return Reachability.TOO_FAR

	var radii_diff := r - R
	if n < radii_diff * radii_diff:
		return Reachability.TOO_CLOSE

	var orientation := -1.0 if flip_orientation else 1.0

	if method == Solver.INTERSECTION_OF_CIRCLES:
		# a = x/d and h = y/d scale u directly, so d = sqrt(n) is never needed.
		var a := ((r - R) * (r + R) + n) / (2.0 * n)
		var h := sqrt(maxf(r * r / n - a * a, 0.0)) * orientation
		midjoint = Vector2(a * u.x - h * u.y, a * u.y + h * u.x)
	else:
		var d := sqrt(n)
		var theta := acos(clampf(((r - R) * (r + R) + n) / (2.0 * r * d), -1.0, 1.0))
		if is_nan(theta):
			theta = 0.0
		var midjoint_angle := atan2(u.y, u.x) + theta * orientation
		midjoint = Vector2(cos(midjoint_angle), sin(midjoint_angle)) * r

	return Reachability.REACHABLE


func _solve_intersecton_of_circles() -> Reachability:
	return _solve(Solver.INTERSECTION_OF_CIRCLES)


func _solve_law_of_cosines() -> Reachability:
	return _solve(Solver.LAW_OF_COSINES)


func _process(_delta) -> void:
	var r := upper_length
	var R := lower_length

	target = to_local(get_global_mouse_position())

	# Alternate order to reduce systematic first/second-run bias. Save each
	# result so only the selected solver drives the displayed limb.
	var results: Array[Vector2] = [midjoint, midjoint]
	var statuses: Array[Reachability] = [Reachability.REACHABLE, Reachability.REACHABLE]
	var timings: Array[float] = [0.0, 0.0]
	for offset in range(2):
		var method := (_benchmark_frame + offset) % 2
		var started := Time.get_ticks_usec()
		for iteration in BENCHMARK_CALLS:
			statuses[method] = _solve(method)
		timings[method] = float(Time.get_ticks_usec() - started) / BENCHMARK_CALLS
		results[method] = midjoint
	midjoint = results[solver]
	var reachability: Reachability = statuses[solver]
	var native_timings := Vector2(-1, -1)
	if native_solver != null:
		var started := Time.get_ticks_usec()
		var native: Array = native_solver.benchmark(
			target.x,
			target.y,
			r,
			R,
			-1.0 if flip_orientation else 1.0,
			float(NATIVE_BENCHMARK_CALLS),
			float(_benchmark_frame % 2)
		)
		native_bridge_usec = Time.get_ticks_usec() - started
		native_timings = Vector2(native[0], native[1])
		var native_pose := Vector2(native[2 + solver * 2], native[3 + solver * 2])
		pose_difference = (
			native_pose.distance_to(results[solver])
			if reachability == Reachability.REACHABLE
			else 0.0
		)
		if use_native_result:
			reachability = int(native[6 + solver]) as Reachability
			if reachability == Reachability.REACHABLE:
				midjoint = native_pose
	_benchmark_frame += 1
	last_reachability = reachability
	timings_recorded.emit(timings[0], timings[1], native_timings.x, native_timings.y)

	match reachability:
		Reachability.REACHABLE:
			end_effector = target
		Reachability.TOO_FAR:
			end_effector = target.normalized() * (r + R)
			midjoint = target.normalized() * r
		Reachability.TOO_CLOSE:
			end_effector = target.normalized() * (r - R)
			midjoint = target.normalized() * r

	queue_redraw()


func _draw() -> void:
	var points = PackedVector2Array([Vector2.ZERO, midjoint, end_effector])
	draw_polyline(points, line_color, line_width)
	draw_circle(Vector2.ZERO, joint_radius, joint_color)
	draw_circle(midjoint, joint_radius, joint_color)
	draw_circle(end_effector, joint_radius, joint_color)
	draw_circle(target, target_radius, target_color)
