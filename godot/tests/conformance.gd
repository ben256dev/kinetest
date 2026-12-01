# Runs the GDScript solvers (Limb._solve) and the native extension
# (NativeIK.solve, typed ptrcall) over the conformance cases and writes the
# same results format as tests/harness.c, for tests/check.py.
#
# godot4 --headless --path godot --script res://tests/conformance.gd -- <cases.bin> <results.bin>
extends SceneTree


func _initialize() -> void:
	var args := OS.get_cmdline_user_args()
	if args.size() != 2:
		push_error("usage: -- <cases.bin> <results.bin>")
		quit(2)
		return
	var f := FileAccess.open(args[0], FileAccess.READ)
	if f == null or f.get_buffer(4).get_string_from_ascii() != "IKC1":
		push_error("not an IKC1 case file: %s" % args[0])
		quit(2)
		return
	var count := f.get_32()
	var categories := f.get_32()
	f.seek(f.get_position() + 32 * categories)
	var data := f.get_buffer(count * 28)
	f.close()

	var has_native := ClassDB.class_exists("NativeIK")
	if not has_native:
		push_warning("NativeIK unavailable: only GDScript results will be written")
	var native: Object = ClassDB.instantiate("NativeIK") if has_native else null
	var limb: Limb = load("res://scripts/limb.gd").new()

	# [name, frame (1 = base-relative), orientation, kind, method]
	var impls := []
	for o in [1, -1]:
		for method in [Limb.Solver.INTERSECTION_OF_CIRCLES, Limb.Solver.LAW_OF_COSINES]:
			var label := ("circles" if method == 0 else "cosines") + ("" if o == 1 else " flip")
			impls.append(["gdscript " + label, 1, o, "gd", method])
			if has_native:
				impls.append(["native solve " + label, 1, o, "native", method])

	var out := PackedByteArray()
	out.append_array("IKR1".to_ascii_buffer())
	var header := PackedByteArray()
	header.resize(8)
	header.encode_u32(0, count)
	header.encode_u32(4, impls.size())
	out.append_array(header)
	for impl in impls:
		var name: PackedByteArray = (impl[0] as String).to_ascii_buffer()
		name.resize(32)
		out.append_array(name)
		var meta := PackedByteArray([impl[1], (impl[2] + 256) % 256])
		out.append_array(meta)
	var platform := ("godot-%s-%s" % [OS.get_name(), Engine.get_architecture_name()]).to_ascii_buffer()
	platform.resize(32)
	out.append_array(platform)

	var block := PackedByteArray()
	block.resize(count * 12)
	for impl in impls:
		var o: float = impl[2]
		var method: int = impl[4]
		var gd: bool = impl[3] == "gd"
		limb.flip_orientation = o < 0
		for i in count:
			var p := i * 28
			var base := Vector2(data.decode_float(p + 4), data.decode_float(p + 8))
			var end := Vector2(data.decode_float(p + 12), data.decode_float(p + 16))
			var r := data.decode_float(p + 20)
			var R := data.decode_float(p + 24)
			var target := end - base  # float32 Vector2 math, same as the C side
			var status: int
			var mid := Vector2.ZERO
			if gd:
				limb.upper_length = r
				limb.lower_length = R
				limb.target = target
				limb.midjoint = Vector2.ZERO
				status = limb._solve(method)
				if status == Limb.Reachability.REACHABLE:
					mid = limb.midjoint
			else:
				var res: Vector3 = native.solve(target, r, R, o, method)
				status = int(res.z)
				mid = Vector2(res.x, res.y)
			block.encode_s32(i * 12, status)
			block.encode_float(i * 12 + 4, mid.x)
			block.encode_float(i * 12 + 8, mid.y)
		out.append_array(block)
	limb.free()

	var w := FileAccess.open(args[1], FileAccess.WRITE)
	w.store_buffer(out)
	w.close()
	print("%s: %d cases x %d implementations -> %s" % [platform.get_string_from_ascii(), count, impls.size(), args[1]])
	quit(0)
