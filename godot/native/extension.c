#define _POSIX_C_SOURCE 200809L
#if defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#define IK_EXPORT __declspec(dllexport)
#else
#define IK_EXPORT __attribute__((visibility("default")))
#endif
#include "gdextension_interface.h"
#include "abi_sizes.h"
#include "solvers.h"
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <time.h>

/* Opaque engine value sizes come from this Godot executable's API dump. */
typedef union { uint8_t bytes[IK_VARIANT_SIZE]; uint64_t alignment; } Variant;
typedef union { uint8_t bytes[IK_STRING_NAME_SIZE]; uint64_t alignment; } StringName;
static GDExtensionClassLibraryPtr library;
static StringName class_name, parent_name, append_name;
static GDExtensionInterfaceStringNameNewWithLatin1Chars name_new;
static GDExtensionPtrDestructor name_destroy, string_destroy;
static GDExtensionInterfaceStringNewWithUtf8Chars string_new;
static GDExtensionInterfaceClassdbConstructObject construct_object;
static GDExtensionInterfaceObjectSetInstance set_instance;
static GDExtensionInterfaceClassdbRegisterExtensionClass2 register_class;
static GDExtensionInterfaceClassdbUnregisterExtensionClass unregister_class;
static GDExtensionInterfaceClassdbRegisterExtensionClassMethod register_method;
static GDExtensionInterfaceVariantConstruct variant_construct;
static GDExtensionInterfaceVariantCall variant_call;
static GDExtensionInterfaceVariantDestroy variant_destroy;
static GDExtensionInterfaceVariantNewNil variant_nil;
static GDExtensionInterfaceVariantGetType variant_type;
static GDExtensionVariantFromTypeConstructorFunc from_float;
static GDExtensionTypeFromVariantConstructorFunc to_float, to_int, to_array;

/* Godot's standard (single-precision) builds store Vector2/Vector3 as floats. */
typedef struct { float x, y; } Vec2f;
typedef struct { float x, y, z; } Vec3f;
_Static_assert(sizeof(Vec2f) == IK_VECTOR2_SIZE, "Vector2 layout (double-precision Godot build?)");
_Static_assert(sizeof(Vec3f) == IK_VECTOR3_SIZE, "Vector3 layout (double-precision Godot build?)");
typedef union { uint8_t bytes[IK_PACKED_ARRAY_SIZE]; uint64_t alignment; } PackedArray;
static GDExtensionVariantFromTypeConstructorFunc from_vector3, from_vector3_array;
static GDExtensionTypeFromVariantConstructorFunc to_vector2, to_vector2_array;
static GDExtensionInterfacePackedVector2ArrayOperatorIndexConst vector2_array_index;
static GDExtensionInterfacePackedVector3ArrayOperatorIndex vector3_array_index;
static GDExtensionPtrBuiltInMethod vector2_array_size, vector3_array_resize;
static GDExtensionInterfaceVariantGetPtrBuiltinMethod get_builtin_method;
static GDExtensionPtrConstructor vector2_array_new, vector3_array_new;
static GDExtensionPtrDestructor vector2_array_destroy, vector3_array_destroy;

typedef struct { int unused; } NativeIK;
static GDExtensionObjectPtr create_instance(void *userdata) {
    (void)userdata;
    GDExtensionObjectPtr object = construct_object(&parent_name);
    NativeIK *instance = calloc(1, sizeof(*instance));
    if (!instance) abort();
    set_instance(object, &class_name, instance);
    return object;
}
static void free_instance(void *userdata, GDExtensionClassInstancePtr instance) {
    (void)userdata;
    free(instance);
}

static uint64_t now_ns(void) {
#if defined(_WIN32)
    static LARGE_INTEGER frequency;
    LARGE_INTEGER counter;
    if (!frequency.QuadPart) QueryPerformanceFrequency(&frequency);
    QueryPerformanceCounter(&counter);
    return (uint64_t)((double)counter.QuadPart * 1e9 / (double)frequency.QuadPart);
#else
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * UINT64_C(1000000000) + (uint64_t)t.tv_nsec;
#endif
}

/* Solvers live in a separate translation unit, compiled without LTO. Each
 * iteration is a real function call; repeated constant inputs cannot be hoisted.
 * Warmup, engine marshaling, and result allocation are outside the timed loops. */
static void benchmark(const double args[7], GDExtensionVariantPtr output) {
    IKInput input = {(float)args[0], (float)args[1], (float)args[2], (float)args[3], args[4] < 0 ? -1 : 1};
    int count = isfinite(args[5]) ? (int)fmin(100000, fmax(1, args[5])) : 1;
    int first = args[6] != 0;
    IKResult results[2] = {{0}};
    double timings[2] = {0};
    for (int i = 0; i < 16; ++i) {
        results[0] = ik_circles(&input);
        results[1] = ik_cosines(&input);
    }
    for (int offset = 0; offset < 2; ++offset) {
        int method = (first + offset) % 2;
        uint64_t started = now_ns();
        if (method == 0) {
            for (int i = 0; i < count; ++i) results[0] = ik_circles(&input);
        } else {
            for (int i = 0; i < count; ++i) results[1] = ik_cosines(&input);
        }
        timings[method] = (double)(now_ns() - started) / count;
    }
    double values[] = {timings[0], timings[1], results[0].x, results[0].y,
        results[1].x, results[1].y, results[0].status, results[1].status};
    GDExtensionCallError error;
    variant_construct(GDEXTENSION_VARIANT_TYPE_ARRAY, output, NULL, 0, &error);
    for (unsigned i = 0; i < sizeof(values) / sizeof(values[0]); ++i) {
        Variant value, ignored;
        from_float(&value, &values[i]);
        GDExtensionConstVariantPtr arguments[] = {&value};
        variant_call(output, &append_name, arguments, 1, &ignored, &error);
        variant_destroy(&ignored);
        variant_destroy(&value);
    }
}

/* Type-from-variant constructors reinterpret, they don't convert: an INT
 * Variant must be read as int64 and then cast. Caller checks the type. */
static double variant_number(GDExtensionConstVariantPtr value) {
    if (variant_type(value) == GDEXTENSION_VARIANT_TYPE_INT) {
        int64_t integer;
        to_int(&integer, (GDExtensionVariantPtr)value);
        return (double)integer;
    }
    double number;
    to_float(&number, (GDExtensionVariantPtr)value);
    return number;
}

static void call_benchmark(void *userdata, GDExtensionClassInstancePtr instance,
        const GDExtensionConstVariantPtr *arguments, GDExtensionInt count,
        GDExtensionVariantPtr output, GDExtensionCallError *error) {
    (void)userdata; (void)instance;
    *error = (GDExtensionCallError){.error = GDEXTENSION_CALL_OK};
    if (count != 7) {
        error->error = count < 7 ? GDEXTENSION_CALL_ERROR_TOO_FEW_ARGUMENTS : GDEXTENSION_CALL_ERROR_TOO_MANY_ARGUMENTS;
        error->expected = 7;
        variant_nil(output);
        return;
    }
    double args[7];
    for (int i = 0; i < 7; ++i) {
        GDExtensionVariantType type = variant_type(arguments[i]);
        if (type != GDEXTENSION_VARIANT_TYPE_FLOAT && type != GDEXTENSION_VARIANT_TYPE_INT) {
            error->error = GDEXTENSION_CALL_ERROR_INVALID_ARGUMENT;
            error->argument = i;
            error->expected = GDEXTENSION_VARIANT_TYPE_FLOAT;
            variant_nil(output);
            return;
        }
        args[i] = variant_number(arguments[i]);
    }
    benchmark(args, output);
}
static void ptrcall_benchmark(void *userdata, GDExtensionClassInstancePtr instance,
        const GDExtensionConstTypePtr *arguments, GDExtensionTypePtr output) {
    (void)userdata; (void)instance;
    double args[7];
    for (int i = 0; i < 7; ++i) args[i] = *(const double *)arguments[i];
    Variant result;
    benchmark(args, &result);
    to_array(output, &result);
    variant_destroy(&result);
}

/* ---- Direct solving for game code ------------------------------------
 * solve(target, upper, lower, orientation, method) -> Vector3(x, y, status)
 * solve_batch(targets, upper, lower, orientation, method) -> PackedVector3Array
 * method: 0 = circles, 1 = cosines (matches Limb.Solver). Coordinates are
 * relative to the limb base; status matches Limb.Reachability. */
typedef IKResult (*SolverFn)(const IKInput *);
static SolverFn pick_solver(int64_t method) { return method == 1 ? ik_cosines : ik_circles; }

static Vec3f solve(Vec2f target, double upper, double lower, double orientation, int64_t method) {
    IKInput input = {target.x, target.y, (float)upper, (float)lower, orientation < 0 ? -1 : 1};
    IKResult result = pick_solver(method)(&input);
    return (Vec3f){result.x, result.y, (float)result.status};
}

/* output must be a constructed PackedVector3Array. */
static void solve_batch(GDExtensionConstTypePtr targets, double upper, double lower,
        double orientation, int64_t method, GDExtensionTypePtr output) {
    int64_t count = 0, error = 0;
    if (!vector2_array_size || !vector3_array_resize) return; /* hash lookup failed */
    vector2_array_size((GDExtensionTypePtr)targets, NULL, &count, 0);
    GDExtensionConstTypePtr resize_args[] = {&count};
    vector3_array_resize(output, resize_args, &error, 1);
    if (count <= 0 || error != 0) return;
    /* Packed arrays are contiguous: index once, then walk the raw buffers. */
    const Vec2f *in = (const Vec2f *)vector2_array_index(targets, 0);
    Vec3f *out = (Vec3f *)vector3_array_index(output, 0);
    SolverFn solver = pick_solver(method);
    IKInput input = {0, 0, (float)upper, (float)lower, orientation < 0 ? -1 : 1};
    for (int64_t i = 0; i < count; ++i) {
        input.x = in[i].x;
        input.y = in[i].y;
        IKResult result = solver(&input);
        out[i] = (Vec3f){result.x, result.y, (float)result.status};
    }
}

static void ptrcall_solve(void *userdata, GDExtensionClassInstancePtr instance,
        const GDExtensionConstTypePtr *a, GDExtensionTypePtr output) {
    (void)userdata; (void)instance;
    *(Vec3f *)output = solve(*(const Vec2f *)a[0], *(const double *)a[1],
        *(const double *)a[2], *(const double *)a[3], *(const int64_t *)a[4]);
}
static void ptrcall_solve_batch(void *userdata, GDExtensionClassInstancePtr instance,
        const GDExtensionConstTypePtr *a, GDExtensionTypePtr output) {
    (void)userdata; (void)instance;
    solve_batch(a[0], *(const double *)a[1], *(const double *)a[2],
        *(const double *)a[3], *(const int64_t *)a[4], output);
}

/* Variant path (untyped callers): first argument's type is given, the rest are
 * numbers (FLOAT or INT). Returns 0 and fills *error on mismatch. */
static int check_call(const GDExtensionConstVariantPtr *arguments, GDExtensionInt count,
        GDExtensionVariantType first, GDExtensionVariantPtr output, GDExtensionCallError *error) {
    *error = (GDExtensionCallError){.error = GDEXTENSION_CALL_OK};
    if (count != 5) {
        error->error = count < 5 ? GDEXTENSION_CALL_ERROR_TOO_FEW_ARGUMENTS : GDEXTENSION_CALL_ERROR_TOO_MANY_ARGUMENTS;
        error->expected = 5;
        variant_nil(output);
        return 0;
    }
    for (int i = 0; i < 5; ++i) {
        GDExtensionVariantType type = variant_type(arguments[i]);
        int ok = i == 0 ? type == first
            : type == GDEXTENSION_VARIANT_TYPE_FLOAT || type == GDEXTENSION_VARIANT_TYPE_INT;
        if (!ok) {
            error->error = GDEXTENSION_CALL_ERROR_INVALID_ARGUMENT;
            error->argument = i;
            error->expected = i == 0 ? first : GDEXTENSION_VARIANT_TYPE_FLOAT;
            variant_nil(output);
            return 0;
        }
    }
    return 1;
}
static void call_solve(void *userdata, GDExtensionClassInstancePtr instance,
        const GDExtensionConstVariantPtr *a, GDExtensionInt count,
        GDExtensionVariantPtr output, GDExtensionCallError *error) {
    (void)userdata; (void)instance;
    if (!check_call(a, count, GDEXTENSION_VARIANT_TYPE_VECTOR2, output, error)) return;
    Vec2f target;
    to_vector2(&target, (GDExtensionVariantPtr)a[0]);
    Vec3f result = solve(target, variant_number(a[1]), variant_number(a[2]),
        variant_number(a[3]), (int64_t)variant_number(a[4]));
    from_vector3(output, &result);
}
static void call_solve_batch(void *userdata, GDExtensionClassInstancePtr instance,
        const GDExtensionConstVariantPtr *a, GDExtensionInt count,
        GDExtensionVariantPtr output, GDExtensionCallError *error) {
    (void)userdata; (void)instance;
    if (!check_call(a, count, GDEXTENSION_VARIANT_TYPE_PACKED_VECTOR2_ARRAY, output, error)) return;
    PackedArray targets, results;
    vector2_array_new(&targets, NULL);
    vector3_array_new(&results, NULL);
    to_vector2_array(&targets, (GDExtensionVariantPtr)a[0]);
    solve_batch(&targets, variant_number(a[1]), variant_number(a[2]),
        variant_number(a[3]), (int64_t)variant_number(a[4]), &results);
    from_vector3_array(output, &results);
    vector3_array_destroy(&results);
    vector2_array_destroy(&targets);
}

static void register_method_info(const char *method, int count, const char *const *labels,
        const GDExtensionVariantType *types, GDExtensionVariantType return_type,
        GDExtensionClassMethodCall call, GDExtensionClassMethodPtrCall ptrcall) {
    StringName method_name, names[8], empty;
    union { uint8_t bytes[IK_STRING_SIZE]; uint64_t alignment; } empty_string;
    string_new(&empty_string, "");
    name_new(&empty, "", 0);
    name_new(&method_name, method, 0);
    GDExtensionPropertyInfo arguments[8];
    GDExtensionClassMethodArgumentMetadata metadata[8];
    for (int i = 0; i < count; ++i) {
        name_new(&names[i], labels[i], 0);
        arguments[i] = (GDExtensionPropertyInfo){.type = types[i], .name = &names[i], .class_name = &empty, .hint_string = &empty_string};
        metadata[i] = types[i] == GDEXTENSION_VARIANT_TYPE_FLOAT ? GDEXTENSION_METHOD_ARGUMENT_METADATA_REAL_IS_DOUBLE
            : types[i] == GDEXTENSION_VARIANT_TYPE_INT ? GDEXTENSION_METHOD_ARGUMENT_METADATA_INT_IS_INT64
            : GDEXTENSION_METHOD_ARGUMENT_METADATA_NONE;
    }
    GDExtensionPropertyInfo result = {.type = return_type, .name = &empty, .class_name = &empty, .hint_string = &empty_string};
    GDExtensionClassMethodInfo info = {
        .name = &method_name, .call_func = call, .ptrcall_func = ptrcall,
        .method_flags = GDEXTENSION_METHOD_FLAG_NORMAL, .has_return_value = 1,
        .return_value_info = &result, .argument_count = (uint32_t)count,
        .arguments_info = arguments, .arguments_metadata = metadata
    };
    register_method(library, &class_name, &info);
    for (int i = 0; i < count; ++i) name_destroy(&names[i]);
    name_destroy(&method_name);
    name_destroy(&empty);
    string_destroy(&empty_string);
}

static void initialize(void *userdata, GDExtensionInitializationLevel level) {
    (void)userdata;
    if (level != GDEXTENSION_INITIALIZATION_SCENE) return;
    name_new(&class_name, "NativeIK", 0);
    name_new(&parent_name, "RefCounted", 0);
    name_new(&append_name, "append", 0);
    /* Builtin method lookups need a StringName; build temporary ones. */
    StringName size_name, resize_name;
    name_new(&size_name, "size", 0);
    name_new(&resize_name, "resize", 0);
    vector2_array_size = get_builtin_method(GDEXTENSION_VARIANT_TYPE_PACKED_VECTOR2_ARRAY, &size_name, IK_HASH_PACKED_VECTOR2_ARRAY_SIZE);
    vector3_array_resize = get_builtin_method(GDEXTENSION_VARIANT_TYPE_PACKED_VECTOR3_ARRAY, &resize_name, IK_HASH_PACKED_VECTOR3_ARRAY_RESIZE);
    name_destroy(&size_name);
    name_destroy(&resize_name);
    GDExtensionClassCreationInfo2 info = {
        .is_exposed = 1, .create_instance_func = create_instance, .free_instance_func = free_instance
    };
    register_class(library, &class_name, &parent_name, &info);
    const GDExtensionVariantType F = GDEXTENSION_VARIANT_TYPE_FLOAT, I = GDEXTENSION_VARIANT_TYPE_INT;
    const char *bench_labels[] = {"x", "y", "upper", "lower", "orientation", "iterations", "first_solver"};
    const GDExtensionVariantType bench_types[] = {F, F, F, F, F, F, F};
    register_method_info("benchmark", 7, bench_labels, bench_types, GDEXTENSION_VARIANT_TYPE_ARRAY,
        call_benchmark, ptrcall_benchmark);
    const char *solve_labels[] = {"target", "upper", "lower", "orientation", "method"};
    const GDExtensionVariantType solve_types[] = {GDEXTENSION_VARIANT_TYPE_VECTOR2, F, F, F, I};
    register_method_info("solve", 5, solve_labels, solve_types, GDEXTENSION_VARIANT_TYPE_VECTOR3,
        call_solve, ptrcall_solve);
    const char *batch_labels[] = {"targets", "upper", "lower", "orientation", "method"};
    const GDExtensionVariantType batch_types[] = {GDEXTENSION_VARIANT_TYPE_PACKED_VECTOR2_ARRAY, F, F, F, I};
    register_method_info("solve_batch", 5, batch_labels, batch_types, GDEXTENSION_VARIANT_TYPE_PACKED_VECTOR3_ARRAY,
        call_solve_batch, ptrcall_solve_batch);
}
static void deinitialize(void *userdata, GDExtensionInitializationLevel level) {
    (void)userdata;
    if (level != GDEXTENSION_INITIALIZATION_SCENE) return;
    unregister_class(library, &class_name);
    name_destroy(&append_name);
    name_destroy(&parent_name);
    name_destroy(&class_name);
}

#define LOAD(type, variable, symbol) variable = (type)(void (*)(void))get_proc(symbol); if (!variable) return 0
IK_EXPORT GDExtensionBool kinetest_library_init(
        GDExtensionInterfaceGetProcAddress get_proc, GDExtensionClassLibraryPtr lib,
        GDExtensionInitialization *initialization) {
    library = lib;
    LOAD(GDExtensionInterfaceStringNameNewWithLatin1Chars, name_new, "string_name_new_with_latin1_chars");
    LOAD(GDExtensionInterfaceClassdbConstructObject, construct_object, "classdb_construct_object");
    LOAD(GDExtensionInterfaceObjectSetInstance, set_instance, "object_set_instance");
    LOAD(GDExtensionInterfaceClassdbRegisterExtensionClass2, register_class, "classdb_register_extension_class2");
    LOAD(GDExtensionInterfaceClassdbUnregisterExtensionClass, unregister_class, "classdb_unregister_extension_class");
    LOAD(GDExtensionInterfaceClassdbRegisterExtensionClassMethod, register_method, "classdb_register_extension_class_method");
    LOAD(GDExtensionInterfaceVariantConstruct, variant_construct, "variant_construct");
    LOAD(GDExtensionInterfaceVariantCall, variant_call, "variant_call");
    LOAD(GDExtensionInterfaceVariantDestroy, variant_destroy, "variant_destroy");
    LOAD(GDExtensionInterfaceVariantNewNil, variant_nil, "variant_new_nil");
    LOAD(GDExtensionInterfaceVariantGetType, variant_type, "variant_get_type");
    GDExtensionInterfaceVariantGetPtrDestructor get_destructor;
    GDExtensionInterfaceGetVariantFromTypeConstructor get_from;
    GDExtensionInterfaceGetVariantToTypeConstructor get_to;
    LOAD(GDExtensionInterfaceVariantGetPtrDestructor, get_destructor, "variant_get_ptr_destructor");
    LOAD(GDExtensionInterfaceGetVariantFromTypeConstructor, get_from, "get_variant_from_type_constructor");
    LOAD(GDExtensionInterfaceGetVariantToTypeConstructor, get_to, "get_variant_to_type_constructor");
    LOAD(GDExtensionInterfaceStringNewWithUtf8Chars, string_new, "string_new_with_utf8_chars");
    string_destroy = get_destructor(GDEXTENSION_VARIANT_TYPE_STRING);
    name_destroy = get_destructor(GDEXTENSION_VARIANT_TYPE_STRING_NAME);
    from_float = get_from(GDEXTENSION_VARIANT_TYPE_FLOAT);
    to_float = get_to(GDEXTENSION_VARIANT_TYPE_FLOAT);
    to_array = get_to(GDEXTENSION_VARIANT_TYPE_ARRAY);
    to_int = get_to(GDEXTENSION_VARIANT_TYPE_INT);
    to_vector2 = get_to(GDEXTENSION_VARIANT_TYPE_VECTOR2);
    to_vector2_array = get_to(GDEXTENSION_VARIANT_TYPE_PACKED_VECTOR2_ARRAY);
    from_vector3 = get_from(GDEXTENSION_VARIANT_TYPE_VECTOR3);
    from_vector3_array = get_from(GDEXTENSION_VARIANT_TYPE_PACKED_VECTOR3_ARRAY);
    GDExtensionInterfaceVariantGetPtrConstructor get_constructor;
    LOAD(GDExtensionInterfaceVariantGetPtrBuiltinMethod, get_builtin_method, "variant_get_ptr_builtin_method");
    LOAD(GDExtensionInterfaceVariantGetPtrConstructor, get_constructor, "variant_get_ptr_constructor");
    LOAD(GDExtensionInterfacePackedVector2ArrayOperatorIndexConst, vector2_array_index, "packed_vector2_array_operator_index_const");
    LOAD(GDExtensionInterfacePackedVector3ArrayOperatorIndex, vector3_array_index, "packed_vector3_array_operator_index");
    vector2_array_new = get_constructor(GDEXTENSION_VARIANT_TYPE_PACKED_VECTOR2_ARRAY, 0);
    vector3_array_new = get_constructor(GDEXTENSION_VARIANT_TYPE_PACKED_VECTOR3_ARRAY, 0);
    vector2_array_destroy = get_destructor(GDEXTENSION_VARIANT_TYPE_PACKED_VECTOR2_ARRAY);
    vector3_array_destroy = get_destructor(GDEXTENSION_VARIANT_TYPE_PACKED_VECTOR3_ARRAY);
    if (!vector2_array_new || !vector3_array_new) return 0;
    *initialization = (GDExtensionInitialization){
        .minimum_initialization_level = GDEXTENSION_INITIALIZATION_SCENE,
        .initialize = initialize, .deinitialize = deinitialize
    };
    return 1;
}
