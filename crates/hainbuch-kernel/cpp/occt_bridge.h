#pragma once

#include <TopoDS_Shape.hxx>
#include <TopTools_ListOfShape.hxx>
#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rust/cxx.h"

namespace hainbuch {

struct FaceMeta;
struct EdgeMeta;
struct TessellationResult;
struct MassPropsResult;
struct InertiaPropsResult;
struct CollisionResult;
struct HlrProjectionResult;
struct FaceFrameResult;
struct FaceMeasureFfiResult;
struct ProjectedCurveFfi;
struct GeometryAuditFfiResult;
struct SurfaceContinuityFfiResult;
struct SeamEdgeContinuityFfi;
struct SurfaceSeamContinuityFfiResult;
struct CurvatureCombSampleFfi;
struct DeepHealFfiResult;
struct FaceHistoryEntryFfi;
struct ShapeHistoryFfi;
struct EdgeAdjacencyFfi;
struct BrepPointProjectionFfi;
struct BooleanRecoveryFfi;
struct HealingMatchAuditFfi;
struct BipartiteAssignmentAuditFfi;
struct OcctMutexProfileFfi;
struct OcctGlobalMutexProfileFfi;
struct OcctThreadMutexProfileFfi;
struct OcctRetirementTelemetryFfi;
struct OcctRetireCapsFfi;
struct OcctMemoryLedgerFfi;
struct OcctTestLockGuard;
struct PmiDatumFfi;
struct PmiGdtFfi;
struct MeshFaceCheckFfi;
struct MeshBrepAuditFfi;
struct BrepHoleFfi;
struct RecognizedHoleEditFfiResult;

struct FaceHistoryRecordCpp {
    uint32_t out_face_id = 0;
    uint8_t role = 0;
    uint32_t source_id = 0;
    uint32_t split_index = 0;
};

struct BooleanRecoveryRecordCpp {
    bool used_boolean = false;
    uint32_t stage_used = 0;
    bool healing_applied = false;
    double fuzzy_used_mm = 0.0;
    double max_allowed_fuzzy_mm = 0.0;
    double min_edge_length_mm = 0.0;
    double model_scale_mm = 0.0;
    double max_existing_tol_mm = 0.0;
    double min_gap_guard_mm = 0.0;
    uint32_t healing_ambiguous_faces = 0;
    uint32_t healing_unmatched_faces = 0;
};

struct OwnedShapeBox {
    TopoDS_Shape shape;
    OwnedShapeBox() = default;
    explicit OwnedShapeBox(const TopoDS_Shape& s) : shape(s) {}
};

struct ShapeHandle {
    std::unique_ptr<OwnedShapeBox> owned_shape;
    TopoDS_Shape& shape;
    std::vector<FaceHistoryRecordCpp> face_history;
    std::vector<uint32_t> deleted_a_faces;
    std::vector<uint32_t> deleted_b_faces;
    BooleanRecoveryRecordCpp boolean_recovery;
    // Authoritative measured native OCCT footprint (topology, NURBS/Bezier geometry,
    // PCurves, and embedded Poly_Triangulation/Polygon buffers) currently registered in
    // the process-wide live ledger. Read in `~ShapeHandle` with zero OCCT calls and
    // zero heap allocations.
    mutable std::atomic<uint64_t> accounted_live_bytes_{0};

    ShapeHandle();
    explicit ShapeHandle(const TopoDS_Shape& s);
    ~ShapeHandle();
    ShapeHandle(const ShapeHandle&) = delete;
    ShapeHandle& operator=(const ShapeHandle&) = delete;
    ShapeHandle(ShapeHandle&&) = delete;
    ShapeHandle& operator=(ShapeHandle&&) = delete;

    uint64_t estimated_retire_bytes() const noexcept {
        return accounted_live_bytes_.load(std::memory_order_acquire);
    }

    // Re-measures `shape` while `g_occt_kernel_mutex` is held and applies the exact signed
    // delta to the process-wide live memory ledger (zero double-counting, zero drift).
    uint64_t refresh_measured_memory_locked() const noexcept;
};

struct OwnedShapeBatchBox {
    TopTools_ListOfShape shapes;
};

struct ShapeBatchBuilder {
    std::unique_ptr<OwnedShapeBatchBox> owned_shapes;
    TopTools_ListOfShape& shapes;
    std::atomic<uint64_t> accounted_live_bytes_{0};
    ShapeBatchBuilder();
    ~ShapeBatchBuilder();
    ShapeBatchBuilder(const ShapeBatchBuilder&) = delete;
    ShapeBatchBuilder& operator=(const ShapeBatchBuilder&) = delete;
    ShapeBatchBuilder(ShapeBatchBuilder&&) = delete;
    ShapeBatchBuilder& operator=(ShapeBatchBuilder&&) = delete;

    uint64_t estimated_retire_bytes() const noexcept {
        return accounted_live_bytes_.load(std::memory_order_acquire);
    }

    void add_accounted_bytes(uint64_t delta) noexcept;
};

std::unique_ptr<ShapeHandle> make_box(
    double dx, double dy, double dz,
    double ox, double oy, double oz);

std::unique_ptr<ShapeHandle> make_cylinder(
    double radius, double height,
    double ox, double oy, double oz,
    double ax, double ay, double az);

std::unique_ptr<ShapeHandle> extrude_polygon(
    double ox, double oy, double oz,
    double ux, double uy, double uz,
    double vx, double vy, double vz,
    double nx, double ny, double nz,
    rust::Slice<const double> pts_xy,
    double depth,
    bool symmetric);

std::unique_ptr<ShapeHandle> extrude_circle(
    double ox, double oy, double oz,
    double ux, double uy, double uz,
    double vx, double vy, double vz,
    double nx, double ny, double nz,
    double cx, double cy, double radius,
    double depth,
    bool symmetric);

std::unique_ptr<ShapeHandle> make_extrude_ellipse_on_frame(
    double ox, double oy, double oz,
    double nx, double ny, double nz,
    double ux, double uy, double uz,
    double vx, double vy, double vz,
    double cx, double cy,
    double rx, double ry,
    double rot_rad,
    double height,
    bool symmetric);

std::unique_ptr<ShapeHandle> make_extrude_bspline_on_frame(
    double ox, double oy, double oz,
    double nx, double ny, double nz,
    double ux, double uy, double uz,
    double vx, double vy, double vz,
    rust::Slice<const double> flat_xy,
    double height,
    bool symmetric);

/// Mixed analytical wire extrusion: `seg_types` (0 = Line, 1 = Arc3Pt),
/// `seg_coords` has 6 doubles per segment: `[x0, y0, xm, ym, x1, y1]` (xm, ym ignored for Line).
std::unique_ptr<ShapeHandle> extrude_wire_segments(
    double ox, double oy, double oz,
    double ux, double uy, double uz,
    double vx, double vy, double vz,
    double nx, double ny, double nz,
    rust::Slice<const uint8_t> seg_types,
    rust::Slice<const double> seg_coords,
    double depth,
    bool symmetric);

std::unique_ptr<ShapeHandle> revolve_polygon(
    double ox, double oy, double oz,
    double ux, double uy, double uz,
    double vx, double vy, double vz,
    rust::Slice<const double> pts_xy,
    double ax_ox, double ax_oy, double ax_oz,
    double ax_dx, double ax_dy, double ax_dz,
    double angle_deg);

std::unique_ptr<ShapeHandle> boolean_fuse(const ShapeHandle& a, const ShapeHandle& b);
std::unique_ptr<ShapeHandle> boolean_cut(const ShapeHandle& a, const ShapeHandle& b);
std::unique_ptr<ShapeHandle> boolean_common(const ShapeHandle& a, const ShapeHandle& b);
std::unique_ptr<ShapeHandle> unify_same_domain_shape(const ShapeHandle& shape);

std::unique_ptr<ShapeBatchBuilder> new_shape_batch_builder();
void add_shape_to_batch(ShapeBatchBuilder& batch, const ShapeHandle& shape);
std::unique_ptr<ShapeHandle> fuse_many_shapes(
    const ShapeHandle& base,
    const ShapeBatchBuilder& tools);
std::unique_ptr<ShapeHandle> cut_many_shapes(
    const ShapeHandle& base,
    const ShapeBatchBuilder& tools);

std::unique_ptr<ShapeHandle> deep_heal_shape(
    const ShapeHandle& shape,
    DeepHealFfiResult& report);

std::unique_ptr<ShapeHandle> delete_faces_shape(
    const ShapeHandle& shape,
    rust::Slice<const uint32_t> face_ids);

std::unique_ptr<ShapeHandle> move_face_shape(
    const ShapeHandle& shape,
    uint32_t face_id,
    double offset_mm);

std::unique_ptr<ShapeHandle> split_face_shape(
    const ShapeHandle& shape,
    uint32_t face_id,
    double ox, double oy, double oz,
    double ux, double uy, double uz,
    double vx, double vy, double vz,
    double nx, double ny, double nz);

std::unique_ptr<ShapeHandle> apply_fillet(
    const ShapeHandle& shape,
    rust::Slice<const uint32_t> edge_ids,
    double radius);

std::unique_ptr<ShapeHandle> apply_variable_fillet(
    const ShapeHandle& shape,
    rust::Slice<const uint32_t> edge_ids,
    double radius_start,
    double radius_end);

std::unique_ptr<ShapeHandle> apply_chamfer(
    const ShapeHandle& shape,
    rust::Slice<const uint32_t> edge_ids,
    double distance);

std::unique_ptr<ShapeHandle> apply_chamfer_two_dist(
    const ShapeHandle& shape,
    rust::Slice<const uint32_t> edge_ids,
    double dist1,
    double dist2);

std::unique_ptr<ShapeHandle> apply_shell(
    const ShapeHandle& shape,
    rust::Slice<const uint32_t> remove_face_ids,
    double thickness);

std::unique_ptr<ShapeHandle> apply_multi_thickness_shell(
    const ShapeHandle& shape,
    rust::Slice<const uint32_t> remove_face_ids,
    double default_thickness,
    rust::Slice<const uint32_t> override_face_ids,
    rust::Slice<const double> override_thicknesses);

std::unique_ptr<ShapeHandle> thicken_face_shape(
    const ShapeHandle& shape,
    uint32_t face_id,
    double thickness_mm,
    bool both_sides);

std::unique_ptr<ShapeHandle> make_fill_boundary_patch(
    rust::Slice<const double> flat_xyz,
    double thickness_mm);
std::unique_ptr<ShapeHandle> knit_sew_shape(
    const ShapeHandle& shape,
    double tolerance_mm);
std::unique_ptr<ShapeHandle> make_ruled_surface_solid(
    rust::Slice<const double> loop_a_xyz,
    rust::Slice<const double> loop_b_xyz,
    double thickness_mm);

std::unique_ptr<ShapeHandle> trim_solid_by_plane(
    const ShapeHandle& shape,
    double ox, double oy, double oz,
    double nx, double ny, double nz);

std::unique_ptr<ShapeHandle> extend_face_solid(
    const ShapeHandle& shape,
    uint32_t face_id,
    double distance_mm);

std::unique_ptr<ShapeHandle> make_g2_boundary_patch(
    rust::Slice<const double> boundary_xyz,
    rust::Slice<const double> guide_xyz,
    double thickness_mm);

std::unique_ptr<ShapeHandle> make_g1_boundary_patch_on_face(
    const ShapeHandle& shape,
    uint32_t support_face_id,
    rust::Slice<const double> boundary_xyz,
    rust::Slice<const double> guide_xyz,
    double thickness_mm);

std::unique_ptr<ShapeHandle> make_supported_boundary_patch_verified(
    const ShapeHandle& shape,
    uint32_t support_face_id,
    rust::Slice<const double> boundary_xyz,
    rust::Slice<const double> guide_xyz,
    double thickness_mm,
    uint8_t requested_level,
    double pos_tol_mm,
    double angle_tol_deg,
    double curvature_tol_inv_mm,
    uint32_t samples_per_edge,
    SurfaceSeamContinuityFfiResult& report);

rust::Vec<double> extract_face_outer_boundary_f64(
    const ShapeHandle& shape,
    uint32_t face_id,
    double max_deflection_mm);

rust::Vec<double> extract_ordered_edge_chain_f64(
    const ShapeHandle& shape,
    rust::Slice<const uint32_t> edge_ids,
    bool require_closed,
    double tol_mm);

rust::Vec<CurvatureCombSampleFfi> sample_face_curvature_comb_f64(
    const ShapeHandle& shape,
    uint32_t face_id,
    uint32_t grid_u,
    uint32_t grid_v);

rust::Vec<double> project_curve_on_face_3d(
    const ShapeHandle& shape,
    uint32_t face_id,
    rust::Slice<const double> curve_xyz);

std::unique_ptr<ShapeHandle> make_guide_loft_solid(
    rust::Slice<const double> start_loop_xyz,
    rust::Slice<const double> end_loop_xyz,
    rust::Slice<const double> guide_xyz,
    uint32_t num_sections,
    double twist_deg);

std::unique_ptr<ShapeHandle> curve_driven_pattern_shape(
    const ShapeHandle& shape,
    rust::Slice<const double> curve_xyz,
    uint32_t count,
    bool align_tangent);

std::unique_ptr<ShapeHandle> make_loft_circles(
    double ox, double oy, double oz,
    double ux, double uy, double uz,
    double nx, double ny, double nz,
    rust::Slice<const double> heights,
    rust::Slice<const double> radii,
    bool ruled);

std::unique_ptr<ShapeHandle> mirror_shape(
    const ShapeHandle& shape,
    double ox, double oy, double oz,
    double nx, double ny, double nz,
    bool fuse_with_original);

std::unique_ptr<ShapeHandle> make_sweep_pipe(
    rust::Slice<const double> spine_xyz,
    double profile_radius,
    double inner_radius);

std::unique_ptr<ShapeHandle> make_sweep_polygon(
    rust::Slice<const double> spine_xyz,
    rust::Slice<const double> profile_xy);

std::unique_ptr<ShapeHandle> make_sweep_pipe_bspline(
    rust::Slice<const double> flat_xyz,
    double outer_r,
    double inner_r);

std::unique_ptr<ShapeHandle> make_sweep_pipe_wire_segments(
    rust::Slice<const uint8_t> seg_types,
    rust::Slice<const double> seg_pts_xyz,
    double outer_radius,
    double inner_radius);

std::unique_ptr<ShapeHandle> make_sweep_polygon_bspline(
    rust::Slice<const double> flat_xyz,
    rust::Slice<const double> flat_profile_2d);

std::unique_ptr<ShapeHandle> apply_draft_angle(
    const ShapeHandle& shape,
    double ox, double oy, double oz,
    double dx, double dy, double dz,
    double angle_deg);

std::unique_ptr<ShapeHandle> apply_helical_thread(
    const ShapeHandle& shape,
    double ox, double oy, double oz,
    double ax, double ay, double az,
    double nominal_dia_mm,
    double pitch_mm,
    double length_mm,
    bool is_internal,
    bool left_hand);

std::unique_ptr<ShapeHandle> apply_knurl(
    const ShapeHandle& shape,
    double ox, double oy, double oz,
    double ax, double ay, double az,
    double diameter_mm,
    double length_mm,
    double pitch_mm,
    double depth_mm,
    uint8_t pattern_code);

std::unique_ptr<ShapeHandle> apply_revolved_groove(
    const ShapeHandle& shape,
    double ox, double oy, double oz,
    double ax, double ay, double az,
    double base_dia_mm,
    double width_mm,
    double depth_mm,
    bool is_internal);

std::unique_ptr<ShapeHandle> linear_pattern_shape(
    const ShapeHandle& shape,
    uint32_t count_x,
    double spacing_x,
    uint32_t count_z,
    double spacing_z);

std::unique_ptr<ShapeHandle> circular_pattern_shape(
    const ShapeHandle& shape,
    double ax_ox, double ax_oy, double ax_oz,
    double ax_dx, double ax_dy, double ax_dz,
    uint32_t count,
    double total_angle_deg);

std::unique_ptr<ShapeHandle> make_loft_polygons(
    rust::Slice<const uint32_t> section_point_counts,
    rust::Slice<const double> all_xyz,
    bool ruled);

std::unique_ptr<ShapeHandle> copy_shape(const ShapeHandle& shape);

std::unique_ptr<ShapeHandle> transform_shape(
    const ShapeHandle& shape,
    double tx, double ty, double tz,
    double rx_deg, double ry_deg, double rz_deg);

std::unique_ptr<ShapeHandle> combine_compound(
    const ShapeHandle& a,
    const ShapeHandle& b);

CollisionResult check_collision(
    const ShapeHandle& a,
    const ShapeHandle& b);

HlrProjectionResult project_hlr_view(
    const ShapeHandle& shape,
    double dir_x, double dir_y, double dir_z,
    double up_x, double up_y, double up_z,
    double deflection);

rust::Vec<uint8_t> classify_points_in_solid(
    const ShapeHandle& shape,
    rust::Slice<const double> pts_xyz);

FaceFrameResult get_planar_face_frame(
    const ShapeHandle& shape,
    uint32_t face_id);

FaceFrameResult get_cylindrical_face_tangent(
    const ShapeHandle& shape,
    uint32_t face_id,
    double angle_deg);

FaceMeasureFfiResult measure_min_distance(
    const ShapeHandle& shape,
    uint32_t face_a,
    uint32_t face_b);

HlrProjectionResult section_slice_2d(
    const ShapeHandle& shape,
    double ox, double oy, double oz,
    double ux, double uy, double uz,
    double vx, double vy, double vz,
    double nx, double ny, double nz,
    double deflection);

std::unique_ptr<ShapeHandle> section_half_space(
    const ShapeHandle& shape,
    double nx, double ny, double nz,
    double offset);

TessellationResult tessellate_shape(
    const ShapeHandle& shape,
    double linear_deflection,
    double angular_deflection);

MassPropsResult compute_mass_props(const ShapeHandle& shape);
InertiaPropsResult compute_inertia_props(const ShapeHandle& shape);

rust::Vec<ProjectedCurveFfi> project_face_boundary_2d(
    const ShapeHandle& shape,
    uint32_t face_id,
    double ox, double oy, double oz,
    double ux, double uy, double uz,
    double vx, double vy, double vz,
    double nx, double ny, double nz);

rust::Vec<ProjectedCurveFfi> project_edges_to_plane_2d(
    const ShapeHandle& shape,
    rust::Slice<const uint32_t> edge_ids,
    double ox, double oy, double oz,
    double ux, double uy, double uz,
    double vx, double vy, double vz,
    double nx, double ny, double nz);

GeometryAuditFfiResult validate_geometry_report(const ShapeHandle& shape);
rust::Vec<BrepHoleFfi> analyze_brep_holes_f64(const ShapeHandle& shape);
std::unique_ptr<ShapeHandle> edit_recognized_hole_shape(
    const ShapeHandle& shape,
    uint8_t expected_classification,
    rust::Slice<const uint32_t> wall_face_ids,
    rust::Slice<const uint32_t> bottom_face_ids,
    double exp_entry_x, double exp_entry_y, double exp_entry_z,
    double exp_ax_x, double exp_ax_y, double exp_ax_z,
    double exp_diameter_mm,
    double exp_depth_mm,
    uint8_t edit_kind,
    bool has_target_diameter, double target_diameter_mm,
    bool has_target_depth, double target_depth_mm,
    RecognizedHoleEditFfiResult& report);
SurfaceContinuityFfiResult audit_surface_continuity(const ShapeHandle& shape);
ShapeHistoryFfi get_shape_history(const ShapeHandle& shape);
rust::Vec<EdgeAdjacencyFfi> get_edge_face_adjacency(const ShapeHandle& shape);
rust::Vec<BrepPointProjectionFfi> project_points_to_brep_faces(
    const ShapeHandle& shape,
    rust::Slice<const double> pts_xyz,
    rust::Slice<const uint32_t> cand_face_ids,
    rust::Slice<const uint32_t> cand_offsets);
MeshBrepAuditFfi verify_mesh_against_brep_exhaustive(
    const ShapeHandle& shape,
    rust::Slice<const double> world_xyz,
    rust::Slice<const uint32_t> vert_face_ids,
    rust::Slice<const uint32_t> indices,
    rust::Slice<const MeshFaceCheckFfi> mesh_faces,
    double vertex_tol_mm,
    double coord_tol_f64_mm,
    double legacy_coord_tol_mm);
uint64_t estimate_shape_native_memory_bytes(const ShapeHandle& shape);
uint64_t get_shape_accounted_memory_bytes(const ShapeHandle& shape);
BooleanRecoveryFfi get_boolean_recovery_report(const ShapeHandle& shape);
HealingMatchAuditFfi audit_healing_face_match(const ShapeHandle& orig, const ShapeHandle& healed);
BipartiteAssignmentAuditFfi solve_bipartite_face_assignment_ffi(
    uint32_t n_src,
    uint32_t n_cur,
    rust::Slice<const double> flat_costs);
bool check_healing_geom_prerequisites_ffi(
    bool is_planar,
    bool has_normal_a,
    bool has_normal_b,
    bool has_curv_a,
    bool has_curv_b);
struct OcctCancelFlag {
    // Owning shared_ptr<atomic<bool>> so both C++ TLS stack entries and OCCT
    // ThreadCancelProgress indicators keep the atomic flag strictly alive with
    // zero raw pointers and mathematical impossibility of use-after-free.
    std::shared_ptr<std::atomic<bool>> state = std::make_shared<std::atomic<bool>>(false);
    OcctCancelFlag() = default;
    ~OcctCancelFlag() = default;
    OcctCancelFlag(const OcctCancelFlag&) = delete;
    OcctCancelFlag& operator=(const OcctCancelFlag&) = delete;
    OcctCancelFlag(OcctCancelFlag&&) = delete;
    OcctCancelFlag& operator=(OcctCancelFlag&&) = delete;
};

std::unique_ptr<OcctCancelFlag> new_occt_cancel_flag();
void set_occt_cancel_flag(const OcctCancelFlag& flag);
bool is_occt_cancel_flag_set(const OcctCancelFlag& flag);
uint64_t push_occt_thread_cancel_flag(const OcctCancelFlag& flag);
void pop_occt_thread_cancel_flag(uint64_t token_id);
size_t occt_thread_cancel_stack_depth();
bool occt_thread_is_cancelled();

OcctMutexProfileFfi get_occt_mutex_profile();
void reset_occt_mutex_profile();
OcctGlobalMutexProfileFfi get_occt_global_mutex_profile();
OcctThreadMutexProfileFfi get_occt_thread_mutex_profile();
void reset_occt_thread_mutex_profile();
OcctRetirementTelemetryFfi get_occt_retirement_telemetry();
void reset_occt_retirement_telemetry();
uint64_t drain_retired_occt_resources();
OcctRetireCapsFfi set_occt_retirement_caps_for_test(uint64_t max_slots, uint64_t max_bytes);
OcctMemoryLedgerFfi get_occt_memory_ledger();
void reset_occt_memory_ledger_high_water();
uint8_t try_unlock_occt_kernel_mutex_for_test();
size_t occt_kernel_mutex_queued_waiters_for_test();

struct OcctTestLockGuard {
    OcctTestLockGuard();
    ~OcctTestLockGuard();
    OcctTestLockGuard(const OcctTestLockGuard&) = delete;
    OcctTestLockGuard& operator=(const OcctTestLockGuard&) = delete;
    OcctTestLockGuard(OcctTestLockGuard&&) = delete;
    OcctTestLockGuard& operator=(OcctTestLockGuard&&) = delete;
};

std::unique_ptr<OcctTestLockGuard> acquire_occt_kernel_lock_for_test();

struct AssemblyStepPartEntry {
    TopoDS_Shape shape;
    std::string name;
    float r;
    float g;
    float b;
    float a;
};

struct OwnedAssemblyPartsBox {
    std::vector<AssemblyStepPartEntry> parts;
};

struct AssemblyStepBuilder {
    std::string assembly_name;
    std::unique_ptr<OwnedAssemblyPartsBox> owned_parts;
    std::vector<AssemblyStepPartEntry>& parts;
    std::atomic<uint64_t> accounted_live_bytes_{0};
    AssemblyStepBuilder();
    ~AssemblyStepBuilder();
    AssemblyStepBuilder(const AssemblyStepBuilder&) = delete;
    AssemblyStepBuilder& operator=(const AssemblyStepBuilder&) = delete;
    AssemblyStepBuilder(AssemblyStepBuilder&&) = delete;
    AssemblyStepBuilder& operator=(AssemblyStepBuilder&&) = delete;

    uint64_t estimated_retire_bytes() const noexcept {
        return accounted_live_bytes_.load(std::memory_order_acquire);
    }

    void add_accounted_bytes(uint64_t delta) noexcept;
};

void export_step_file(const ShapeHandle& shape, rust::Str path);
void export_step_ap242_file(const ShapeHandle& shape, rust::Str path);
void export_step_ap242_semantic_pmi_file(
    const ShapeHandle& shape,
    rust::Str path,
    rust::Str part_name,
    rust::Slice<const PmiGdtFfi> gdts,
    rust::Slice<const PmiDatumFfi> datums);
std::unique_ptr<AssemblyStepBuilder> new_assembly_step_builder(rust::Str assembly_name);
void add_assembly_step_part(
    AssemblyStepBuilder& builder,
    const ShapeHandle& shape,
    rust::Str name,
    float r,
    float g,
    float b,
    float a);
void write_assembly_step_builder(AssemblyStepBuilder& builder, rust::Str path);
std::unique_ptr<ShapeHandle> import_step_file(rust::Str path);
std::unique_ptr<ShapeHandle> import_iges_shape(rust::Str path);
std::unique_ptr<ShapeHandle> import_brep_shape(rust::Str path);
std::unique_ptr<ShapeHandle> import_stl_shape(rust::Str path);
std::unique_ptr<ShapeHandle> import_stl_shape_scaled(rust::Str path, double scale_factor);
void export_stl_file(const ShapeHandle& shape, rust::Str path, double deflection);
void export_iges_file(const ShapeHandle& shape, rust::Str path);
void export_brep_file(const ShapeHandle& shape, rust::Str path);
rust::String export_brep_ascii(const ShapeHandle& shape);
rust::String occt_version_string();

} // namespace hainbuch
