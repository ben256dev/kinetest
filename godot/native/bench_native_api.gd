# Checks NativeIK.solve / solve_batch against benchmark() through typed and
# untyped calls, then times each way of solving from GDScript.
# godot4 --headless --path godot --script res://native/bench_native_api.gd
extends SceneTree

func _initialize() -> void:
	var native := NativeIK.new()          # typed: ptrcall
	var dyn: RefCounted = NativeIK.new()  # untyped: Variant call
	var bad := 0
	var rng := RandomNumberGenerator.new()
	rng.seed = 7
	var targets := PackedVector2Array()
	for i in 1000:
		targets.append(Vector2(rng.randf_range(-250, 250), rng.randf_range(-250, 250)))
	for method in 2:
		for o in [1.0, -1.0]:
			var batch := native.solve_batch(targets, 100.0, 70.0, o, method)
			var batch_dyn: PackedVector3Array = dyn.solve_batch(targets, 100, 70, o, method)
			if batch.size() != targets.size() or batch != batch_dyn: bad += 1
			for i in targets.size():
				var t := targets[i]
				var r: Array = native.benchmark(t.x, t.y, 100.0, 70.0, o, 1.0, 0.0)
				var want := Vector3(r[2 + method * 2], r[3 + method * 2], r[6 + method])
				var one := native.solve(t, 100.0, 70.0, o, method)
				var one_dyn: Vector3 = dyn.solve(t, 100, 70, o, method)
				if int(want.z) != 0: want = Vector3(0, 0, want.z)
				if one != want or one_dyn != want or batch[i] != want:
					bad += 1
					if bad < 5: print("mismatch ", t, " ", want, " ", one, " ", one_dyn, " ", batch[i])
	# untyped benchmark with int arguments (previously misread as doubles)
	var r_int: Array = dyn.benchmark(80, 60, 100, 100, 1, 1, 0)
	var r_flt: Array = dyn.benchmark(80.0, 60.0, 100.0, 100.0, 1.0, 1.0, 0.0)
	if r_int.slice(2) != r_flt.slice(2):
		bad += 1
		print("int-arg benchmark mismatch ", r_int, r_flt)
	print("empty batch size: ", native.solve_batch(PackedVector2Array(), 100.0, 70.0, 1.0, 0).size())
	print("API checks: ", "PASS" if bad == 0 else "FAIL %d" % bad)

	# ---- timing from GDScript's point of view ----
	var limb: Node2D = load("res://scripts/limb.gd").new()
	limb.target = Vector2(80, 60)
	limb.upper_length = 100
	limb.lower_length = 100
	const N := 200000
	var big := PackedVector2Array()
	big.resize(N)
	big.fill(Vector2(80, 60))
	for method in 2:
		var best_gd := INF; var best_one := INF; var best_dyn := INF; var best_batch := INF
		var t2 := Vector2(80, 60)
		for round in 5:
			var t := Time.get_ticks_usec()
			for i in N: limb._solve(method)
			best_gd = minf(best_gd, (Time.get_ticks_usec() - t) * 1000.0 / N)
			t = Time.get_ticks_usec()
			for i in N: native.solve(t2, 100.0, 100.0, 1.0, method)
			best_one = minf(best_one, (Time.get_ticks_usec() - t) * 1000.0 / N)
			t = Time.get_ticks_usec()
			for i in N: dyn.solve(t2, 100.0, 100.0, 1.0, method)
			best_dyn = minf(best_dyn, (Time.get_ticks_usec() - t) * 1000.0 / N)
			t = Time.get_ticks_usec()
			native.solve_batch(big, 100.0, 100.0, 1.0, method)
			best_batch = minf(best_batch, (Time.get_ticks_usec() - t) * 1000.0 / N)
		print("%s per solve, from GDScript: GDScript %.1f ns | native.solve typed %.1f ns | untyped %.1f ns | solve_batch %.1f ns"
			% ["circles" if method == 0 else "cosines", best_gd, best_one, best_dyn, best_batch])
	limb.free()
	quit(0 if bad == 0 else 1)
