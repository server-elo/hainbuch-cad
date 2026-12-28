#include "occt_bridge.h"
#include "occt_fair_lock.hpp"
#include "hainbuch-kernel/src/lib.rs.h"

#include <fstream>
#include <locale>
#include <map>
#include <mutex>
#include <sstream>

#include <Bnd_Box.hxx>
#include <BOPAlgo_Splitter.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Defeaturing.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepAlgoAPI_Section.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepFilletAPI_MakeChamfer.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepGProp.hxx>
#include <BRepGProp_Face.hxx>
#include <BRepLib.hxx>
#include <BRepLProp_SLProps.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepOffsetAPI_DraftAngle.hxx>
#include <BRepOffsetAPI_MakeFilling.hxx>
#include <BRepOffsetAPI_MakeOffsetShape.hxx>
#include <BRepOffsetAPI_MakePipe.hxx>
#include <BRepOffsetAPI_MakePipeShell.hxx>
#include <BRepOffsetAPI_MakeThickSolid.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>
#include <BRepOffset_MakeOffset.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRepTools.hxx>
#include <BRepTools_History.hxx>
#include <BRepTools_ReShape.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRepTopAdaptor_FClass2d.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <ElCLib.hxx>
#include <ElSLib.hxx>
#include <GCE2d_MakeSegment.hxx>
#include <HLRAlgo_Projector.hxx>
#include <HLRBRep_Algo.hxx>
#include <HLRBRep_HLRToShape.hxx>
#include <IMeshTools_Parameters.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Shell.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <GCPnts_UniformDeflection.hxx>
#include <GProp_GProps.hxx>
#include <GProp_PrincipalProps.hxx>
#include <gp_Mat.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <GeomAPI_PointsToBSpline.hxx>
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <gp_Ax3.hxx>
#include <GeomAbs_CurveType.hxx>
#include <GeomAbs_SurfaceType.hxx>
#include <Geom2d_BezierCurve.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom2d_Line.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_BezierSurface.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_Curve.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <IGESControl_Reader.hxx>
#include <IGESControl_Writer.hxx>
#include <Interface_Static.hxx>
#include <Message.hxx>
#include <Message_Messenger.hxx>
#include <Message_Printer.hxx>
#include <Message_ProgressIndicator.hxx>
#include <Message_ProgressRange.hxx>
#include <Standard_Version.hxx>
#include <Quantity_Color.hxx>
#include <STEPCAFControl_Reader.hxx>
#include <STEPCAFControl_Writer.hxx>
#include <STEPControl_Controller.hxx>
#include <StepBasic_MeasureWithUnit.hxx>
#include <StepBasic_SiUnit.hxx>
#include <StepBasic_SiUnitAndPlaneAngleUnit.hxx>
#include <StepData_StepModel.hxx>
#include <StepDimTol_GeometricTolerance.hxx>
#include <StepRepr_RepresentationItem.hxx>
#include <StepShape_AdvancedBrepShapeRepresentation.hxx>
#include <StepShape_GeometricallyBoundedSurfaceShapeRepresentation.hxx>
#include <StepShape_HArray1OfShell.hxx>
#include <StepShape_ManifoldSolidBrep.hxx>
#include <StepShape_ManifoldSurfaceShapeRepresentation.hxx>
#include <StepShape_OpenShell.hxx>
#include <StepShape_Shell.hxx>
#include <StepShape_ShellBasedSurfaceModel.hxx>
#include <StepShape_ToleranceValue.hxx>
#include <TopTools_MapOfShape.hxx>
#include <TransferBRep.hxx>
#include <Transfer_TransientProcess.hxx>
#include <XSControl_TransferReader.hxx>
#include <XSControl_WorkSession.hxx>
#include <UnitsMethods_LengthUnit.hxx>
#include <TColgp_Array1OfPnt.hxx>
#include <TColgp_HArray1OfPnt.hxx>
#include <TCollection_ExtendedString.hxx>
#include <TDataStd_Name.hxx>
#include <TDocStd_Document.hxx>
#include <Poly_Triangulation.hxx>
#include <Precision.hxx>
#include <ShapeAnalysis_Surface.hxx>
#include <ShapeBuild_ReShape.hxx>
#include <ShapeFix_Edge.hxx>
#include <ShapeFix_Face.hxx>
#include <ShapeFix_FixSmallFace.hxx>
#include <ShapeFix_Shape.hxx>
#include <ShapeFix_Wire.hxx>
#include <ShapeFix_Wireframe.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <STEPControl_Reader.hxx>
#include <STEPControl_Writer.hxx>
#include <RWStl.hxx>
#include <Standard_Failure.hxx>
#include <StlAPI_Reader.hxx>
#include <StlAPI_Writer.hxx>
#include <TopAbs_Orientation.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Iterator.hxx>
#include <TopoDS_Solid.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Wire.hxx>
#include <XCAFApp_Application.hxx>
#include <XCAFDimTolObjects_DatumObject.hxx>
#include <XCAFDimTolObjects_DimensionObject.hxx>
#include <XCAFDimTolObjects_DimensionType.hxx>
#include <XCAFDimTolObjects_GeomToleranceMatReqModif.hxx>
#include <XCAFDimTolObjects_GeomToleranceModif.hxx>
#include <XCAFDimTolObjects_GeomToleranceObject.hxx>
#include <XCAFDimTolObjects_GeomToleranceType.hxx>
#include <XCAFDimTolObjects_GeomToleranceTypeValue.hxx>
#include <XCAFDimTolObjects_GeomToleranceZoneModif.hxx>
#include <XCAFDoc_ColorTool.hxx>
#include <XCAFDoc_Datum.hxx>
#include <XCAFDoc_DimTolTool.hxx>
#include <XCAFDoc_Dimension.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_GeomTolerance.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <TCollection_HAsciiString.hxx>
#include <TDF_LabelSequence.hxx>
#include <gp_Ax1.hxx>
#include <gp_Ax2.hxx>
#include <gp_Ax3.hxx>
#include <gp_Circ.hxx>
#include <gp_Cone.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Dir.hxx>
#include <gp_Dir2d.hxx>
#include <gp_Elips.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>
#include <gp_Pnt2d.hxx>
#include <gp_Sphere.hxx>
#include <gp_Torus.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <iomanip>
#include <limits>
#include <set>
#include <stdexcept>
#include <type_traits>
#include <vector>

namespace hainbuch {

static std::string to_std_string(rust::Str s) {
    return std::string(s.data(), s.size());
}

static std::string occt_err_msg(const Standard_Failure& ex) {
    const char* msg = ex.GetMessageString();
    return (msg && msg[0] != '\0') ? std::string(msg) : std::string("OCCT exception");
}

// Thread-local cooperative cancellation bridge into OpenCASCADE 7.5–7.9 Message_ProgressIndicator.
// Uses an OWNING `std::shared_ptr<std::atomic<bool>>` TLS stack keyed by monotonic token_id
// (zero raw pointers anywhere in TLS or Message_ProgressIndicator -> mathematically immune to
// use-after-free even under arbitrary out-of-order guard drops or OCCT TBB helper threads).
struct CancelStackEntry {
    uint64_t token_id;
    std::shared_ptr<std::atomic<bool>> state;
};
static thread_local std::vector<CancelStackEntry> g_tl_cancel_stack;
static thread_local uint64_t g_tl_cancel_seq = 0;

std::unique_ptr<OcctCancelFlag> new_occt_cancel_flag() {
    return std::make_unique<OcctCancelFlag>();
}

static FairOcctMutex& global_occt_kernel_mutex() noexcept;

void set_occt_cancel_flag(const OcctCancelFlag& flag) {
    if (flag.state) {
        flag.state->store(true, std::memory_order_release);
        global_occt_kernel_mutex().notify_cancel_waiters();
    }
}

bool is_occt_cancel_flag_set(const OcctCancelFlag& flag) {
    return flag.state && flag.state->load(std::memory_order_acquire);
}

uint64_t push_occt_thread_cancel_flag(const OcctCancelFlag& flag) {
    const uint64_t tid = ++g_tl_cancel_seq;
    g_tl_cancel_stack.push_back(CancelStackEntry{tid, flag.state});
    return tid;
}

void pop_occt_thread_cancel_flag(uint64_t token_id) {
    // Reverse scan: O(1) for standard LIFO nesting AND 100% safe for arbitrary out-of-order drops.
    for (size_t i = g_tl_cancel_stack.size(); i > 0; --i) {
        if (g_tl_cancel_stack[i - 1].token_id == token_id) {
            g_tl_cancel_stack.erase(
                g_tl_cancel_stack.begin() + static_cast<std::ptrdiff_t>(i - 1));
            return;
        }
    }
}

size_t occt_thread_cancel_stack_depth() {
    return g_tl_cancel_stack.size();
}

static inline bool occt_is_cancelled() noexcept {
    // Active cancellation if ANY currently active scope on this thread has tripped.
    for (size_t i = g_tl_cancel_stack.size(); i > 0; --i) {
        const auto& st = g_tl_cancel_stack[i - 1].state;
        if (st && st->load(std::memory_order_acquire)) {
            return true;
        }
    }
    return false;
}

bool occt_thread_is_cancelled() {
    return occt_is_cancelled();
}

struct OcctCancelledError : public std::runtime_error {
    explicit OcctCancelledError(const char* op_name)
        : std::runtime_error(
              std::string("E_CANCELLED|") + op_name + " kooperativ abgebrochen") {}
};

static inline void occt_throw_if_cancelled(const char* op_name) {
    if (occt_is_cancelled()) {
        throw OcctCancelledError(op_name);
    }
}

class ThreadCancelProgress final : public Message_ProgressIndicator {
public:
    explicit ThreadCancelProgress(std::vector<std::shared_ptr<std::atomic<bool>>> flags)
        : m_flags(std::move(flags)) {}
    void Show(const Message_ProgressScope&, const Standard_Boolean) override {}
    Standard_Boolean UserBreak() override {
        for (const auto& f : m_flags) {
            if (f && f->load(std::memory_order_acquire)) {
                return Standard_True;
            }
        }
        return Standard_False;
    }

private:
    // Owning shared_ptr snapshot: safe even if OCCT internal parallel threads poll UserBreak().
    std::vector<std::shared_ptr<std::atomic<bool>>> m_flags;
};

static inline Message_ProgressRange make_cancel_progress_range(
    Handle(Message_ProgressIndicator)& holder) {
    if (g_tl_cancel_stack.empty()) {
        return Message_ProgressRange();
    }
    std::vector<std::shared_ptr<std::atomic<bool>>> snapshot;
    snapshot.reserve(g_tl_cancel_stack.size());
    for (const auto& entry : g_tl_cancel_stack) {
        if (entry.state) {
            snapshot.push_back(entry.state);
        }
    }
    if (snapshot.empty()) {
        return Message_ProgressRange();
    }
    holder = new ThreadCancelProgress(std::move(snapshot));
    return holder->Start();
}

#define OCCT_FFI_CATCH_ALL(code_prefix, op_label) \
    catch (const Standard_Failure& ex) { \
        throw std::runtime_error(std::string(code_prefix "|OCCT " op_label " error: ") + occt_err_msg(ex)); \
    } catch (const std::exception&) { \
        throw; \
    } catch (...) { \
        throw std::runtime_error(std::string(code_prefix "|Unknown C++ exception in " op_label)); \
    }

static constexpr double MAX_CAD_DIM = 1e6;

// Guard OpenCASCADE modeling algorithms (BOPAlgo / ChFi3d / BRepOffsetAPI) against
// internal static/global cache races in OCCT 7.6–7.9 when invoked concurrently from
// parallel Rust test threads or concurrent HTTP workers.
//
// Uses `FairOcctMutex` (strict reentrant FIFO queue with intrusive stack-allocated
// `WaiterNode`s, event-driven cancellation wakeups, and zero hot-core barge-in) paired with
// `BoundedRetireQueue` (no-throw deferred handle destruction with bounded count/byte caps).
//
// Process-wide singleton uses intentional process-lifetime heap storage (immortal) plus an
// `atexit` drain so late Rust `OnceLock`/static drops at shutdown never hit Static Destruction
// Order Fiasco, while finite `FairOcctMutex`/`BoundedRetireQueue` instances in unit/sanitizer
// tests destroy cleanly with zero leaks.
static void atexit_drain_retired_occt_resources();

struct GlobalOcctRuntime {
    FairOcctMutex kernel_mutex;
    BoundedRetireQueue retire_queue;
    std::mutex exchange_mutex;

    GlobalOcctRuntime() {
        kernel_mutex.set_pre_unlock_hook(
            &BoundedRetireQueue::pre_unlock_drain_hook,
            &retire_queue);
        std::atexit(&atexit_drain_retired_occt_resources);
    }
};

static GlobalOcctRuntime& global_occt_runtime() noexcept {
    static GlobalOcctRuntime* instance = new GlobalOcctRuntime();
    return *instance;
}

static FairOcctMutex& global_occt_kernel_mutex() noexcept {
    return global_occt_runtime().kernel_mutex;
}

static BoundedRetireQueue& global_occt_retire_queue() noexcept {
    return global_occt_runtime().retire_queue;
}

static void atexit_drain_retired_occt_resources() {
    try {
        (void)global_occt_retire_queue().drain_all(global_occt_kernel_mutex());
    } catch (...) {
    }
}

static FairOcctMutex& g_occt_kernel_mutex = global_occt_kernel_mutex();

struct OcctScopedLock {
    FairOcctMutex& m;
    bool locked = false;
    explicit OcctScopedLock(
        FairOcctMutex& mtx,
        const char* cancellable_op = nullptr)
        : m(mtx) {
        if (cancellable_op != nullptr) {
            const FairLockResult res = m.lock_cancellable([]() noexcept {
                return occt_is_cancelled();
            });
            if (res == FairLockResult::Cancelled) {
                throw OcctCancelledError(cancellable_op);
            }
            locked = true;
            return;
        }
        m.lock_blocking();
        locked = true;
    }
    ~OcctScopedLock() {
        if (locked) {
            m.unlock();
        }
    }
    OcctScopedLock(const OcctScopedLock&) = delete;
    OcctScopedLock& operator=(const OcctScopedLock&) = delete;
};

ShapeHandle::~ShapeHandle() {
    if (owned_shape) {
        const uint64_t est = estimated_retire_bytes();
        global_occt_retire_queue().retire_or_destroy_inline(
            global_occt_kernel_mutex(),
            std::move(owned_shape),
            est);
    }
}

ShapeBatchBuilder::~ShapeBatchBuilder() {
    if (owned_shapes) {
        global_occt_retire_queue().retire_or_destroy_inline(
            global_occt_kernel_mutex(),
            std::move(owned_shapes),
            estimated_bytes);
    }
}

AssemblyStepBuilder::~AssemblyStepBuilder() {
    if (owned_parts) {
        global_occt_retire_queue().retire_or_destroy_inline(
            global_occt_kernel_mutex(),
            std::move(owned_parts),
            estimated_bytes);
    }
}

static bool is_valid_pos(double v, double min_val = 1e-6) {
    return std::isfinite(v) && v > min_val && v <= MAX_CAD_DIM;
}

static bool is_valid_coord(double v) {
    return std::isfinite(v) && std::abs(v) <= MAX_CAD_DIM;
}

static bool is_valid_dir(double dx, double dy, double dz) {
    if (!std::isfinite(dx) || !std::isfinite(dy) || !std::isfinite(dz)) {
        return false;
    }
    double len = std::sqrt(dx * dx + dy * dy + dz * dz);
    return std::isfinite(len) && len >= 1e-9;
}

/// Computes the true topological outward normal of a planar `TopoDS_Face`, accounting for BOTH
/// left-handed `gp_Pln` coordinate systems (`!pln.Direct()`, produced by `BRepFilletAPI_MakeChamfer`
/// and mirror transforms where `du x dv == -pln.Axis().Direction()`) AND `face.Orientation()`.
static gp_Dir planar_face_outward_normal(
    const TopoDS_Face& face,
    const BRepAdaptor_Surface& surf) {
    gp_Pln pln = surf.Plane();
    gp_Dir dir = pln.Axis().Direction();
    if (!pln.Direct()) {
        dir.Reverse();
    }
    if (face.Orientation() == TopAbs_REVERSED) {
        dir.Reverse();
    }
    return dir;
}

static bool normalize_plane_frame(
    double raw_ux, double raw_uy, double raw_uz,
    double raw_vx, double raw_vy, double raw_vz,
    double raw_nx, double raw_ny, double raw_nz,
    gp_Vec& u_vec, gp_Vec& v_vec, gp_Vec& n_vec) {
    if (!is_valid_dir(raw_ux, raw_uy, raw_uz) ||
        !is_valid_dir(raw_vx, raw_vy, raw_vz) ||
        !is_valid_dir(raw_nx, raw_ny, raw_nz)) {
        return false;
    }
    u_vec = gp_Vec(gp_Dir(raw_ux, raw_uy, raw_uz));
    v_vec = gp_Vec(gp_Dir(raw_vx, raw_vy, raw_vz));
    n_vec = gp_Vec(gp_Dir(raw_nx, raw_ny, raw_nz));
    gp_Vec uv_cross = u_vec.Crossed(v_vec);
    if (uv_cross.Magnitude() < 1e-6) {
        return false;
    }
    if (std::abs(gp_Vec(gp_Dir(uv_cross)).Dot(n_vec)) < 1e-4) {
        return false;
    }
    return true;
}

static void collect_resolved_face_ids(
    const TopoDS_Shape& candidate,
    const TopTools_IndexedMapOfShape& out_faces,
    const Handle(BRepTools_History)& fix_hist,
    std::vector<uint32_t>& out_ids) {
    if (candidate.IsNull()) {
        return;
    }
    auto push_unique = [&](int idx) {
        if (idx >= 1) {
            uint32_t fid = static_cast<uint32_t>(idx);
            if (std::find(out_ids.begin(), out_ids.end(), fid) == out_ids.end()) {
                out_ids.push_back(fid);
            }
        }
    };
    for (TopExp_Explorer exp(candidate, TopAbs_FACE); exp.More(); exp.Next()) {
        const TopoDS_Shape& f = exp.Current();
        int direct = out_faces.FindIndex(f);
        if (direct >= 1) {
            push_unique(direct);
            continue;
        }
        if (!fix_hist.IsNull() && !fix_hist->IsRemoved(f)) {
            const TopTools_ListOfShape& mods = fix_hist->Modified(f);
            for (TopTools_ListOfShape::Iterator it(mods); it.More(); it.Next()) {
                for (TopExp_Explorer mexp(it.Value(), TopAbs_FACE); mexp.More(); mexp.Next()) {
                    push_unique(out_faces.FindIndex(mexp.Current()));
                }
            }
            const TopTools_ListOfShape& gens = fix_hist->Generated(f);
            for (TopTools_ListOfShape::Iterator it(gens); it.More(); it.Next()) {
                for (TopExp_Explorer gexp(it.Value(), TopAbs_FACE); gexp.More(); gexp.Next()) {
                    push_unique(out_faces.FindIndex(gexp.Current()));
                }
            }
        }
    }
}

struct GeometryTolerancePolicyCpp {
    double model_scale_mm = 1.0;
    double min_edge_length_mm = 1.0;
    double max_existing_tol_mm = 1e-7;
    double min_gap_guard_mm = 0.0;
    double max_allowed_fuzzy_mm = 1e-5;
    double stage_fuzzies[3] = {1e-7, 1e-6, 1e-5};
};

struct ShapeFixBudgetCpp {
    double precision_mm = 1e-6;
    double min_tol_mm = 1e-7;
    double max_tol_mm = 1e-4;
    double model_scale_mm = 1.0;
};

struct AnalyticalFaceDescCpp {
    GeomAbs_SurfaceType kind = GeomAbs_OtherSurface;
    gp_Pnt loc;
    gp_Dir dir;
    double radius = 0.0;
    double semi_angle = 0.0;
    double bmin[3] = {0.0, 0.0, 0.0};
    double bmax[3] = {0.0, 0.0, 0.0};
    bool has_bbox = false;
};

static inline double analytical_bbox_euclid_dist(
    const AnalyticalFaceDescCpp& a,
    const AnalyticalFaceDescCpp& b) {
    if (!a.has_bbox || !b.has_bbox) {
        return 0.0;
    }
    double sq = 0.0;
    for (int k = 0; k < 3; ++k) {
        double dk = 0.0;
        if (a.bmax[k] < b.bmin[k]) {
            dk = b.bmin[k] - a.bmax[k];
        } else if (b.bmax[k] < a.bmin[k]) {
            dk = a.bmin[k] - b.bmax[k];
        }
        sq += dk * dk;
    }
    return std::sqrt(sq);
}

static void extract_analytical_faces(
    const TopoDS_Shape& shape,
    std::vector<AnalyticalFaceDescCpp>& out,
    size_t max_faces = 192) {
    if (shape.IsNull()) {
        return;
    }
    TopTools_IndexedMapOfShape faces;
    TopExp::MapShapes(shape, TopAbs_FACE, faces);
    const int n = std::min(faces.Extent(), static_cast<int>(max_faces));
    out.reserve(out.size() + static_cast<size_t>(n));
    for (int i = 1; i <= n; ++i) {
        const TopoDS_Face& f = TopoDS::Face(faces(i));
        try {
            BRepAdaptor_Surface surf(f, Standard_False);
            const GeomAbs_SurfaceType st = surf.GetType();
            if (st != GeomAbs_Plane && st != GeomAbs_Cylinder && st != GeomAbs_Cone) {
                continue;
            }
            AnalyticalFaceDescCpp desc;
            desc.kind = st;
            if (st == GeomAbs_Plane) {
                gp_Pln pln = surf.Plane();
                desc.loc = pln.Location();
                desc.dir = pln.Axis().Direction();
            } else if (st == GeomAbs_Cylinder) {
                gp_Cylinder cyl = surf.Cylinder();
                desc.loc = cyl.Location();
                desc.dir = cyl.Axis().Direction();
                desc.radius = cyl.Radius();
            } else if (st == GeomAbs_Cone) {
                gp_Cone cone = surf.Cone();
                desc.loc = cone.Location();
                desc.dir = cone.Axis().Direction();
                desc.radius = cone.RefRadius();
                desc.semi_angle = cone.SemiAngle();
            }
            Bnd_Box fbb;
            BRepBndLib::Add(f, fbb, Standard_False);
            if (!fbb.IsVoid()) {
                fbb.Get(desc.bmin[0], desc.bmin[1], desc.bmin[2],
                        desc.bmax[0], desc.bmax[1], desc.bmax[2]);
                desc.has_bbox =
                    std::isfinite(desc.bmin[0]) && std::isfinite(desc.bmax[0]) &&
                    std::isfinite(desc.bmin[1]) && std::isfinite(desc.bmax[1]) &&
                    std::isfinite(desc.bmin[2]) && std::isfinite(desc.bmax[2]);
            }
            if (desc.has_bbox) {
                out.push_back(desc);
            }
        } catch (const Standard_Failure&) {
        }
    }
}

static double analytical_face_pair_clearance(
    const AnalyticalFaceDescCpp& a,
    const AnalyticalFaceDescCpp& b,
    double upper_bound_mm) {
    const double bb_dist = analytical_bbox_euclid_dist(a, b);
    if (bb_dist > upper_bound_mm + 1e-3) {
        return 0.0;
    }

    if (a.kind == GeomAbs_Plane && b.kind == GeomAbs_Plane) {
        if (std::abs(a.dir.Dot(b.dir)) <= 0.9999) {
            return 0.0;
        }
        const double d_perp = std::abs(gp_Vec(a.loc, b.loc).Dot(gp_Vec(a.dir)));
        if (d_perp > 1e-9 && d_perp < upper_bound_mm && bb_dist <= d_perp + 1e-3) {
            return d_perp;
        }
        return 0.0;
    }

    if (a.kind == GeomAbs_Cylinder && b.kind == GeomAbs_Cylinder) {
        if (std::abs(a.dir.Dot(b.dir)) <= 0.9999) {
            return 0.0;
        }
        gp_Vec diff(a.loc, b.loc);
        gp_Vec ax(a.dir);
        gp_Vec perp = diff - ax * diff.Dot(ax);
        const double d_c = perp.Magnitude();
        const double r_min = std::min(a.radius, b.radius);
        const double r_max = std::max(a.radius, b.radius);
        double gap = 0.0;
        if (d_c + r_min < r_max - 1e-9) {
            // Coaxial or eccentric nested cylinders (e.g. collet OD/ID sleeve wall, bore near OD).
            gap = r_max - (d_c + r_min);
        } else if (d_c > a.radius + b.radius + 1e-9) {
            // External parallel cylindrical ligament (e.g. two nearby bolt/coolant bores).
            gap = d_c - (a.radius + b.radius);
        } else {
            return 0.0;
        }
        if (gap > 1e-9 && gap < upper_bound_mm && bb_dist <= gap + 1e-3) {
            return gap;
        }
        return 0.0;
    }

    if ((a.kind == GeomAbs_Cylinder && b.kind == GeomAbs_Plane) ||
        (a.kind == GeomAbs_Plane && b.kind == GeomAbs_Cylinder)) {
        const AnalyticalFaceDescCpp& cyl = (a.kind == GeomAbs_Cylinder) ? a : b;
        const AnalyticalFaceDescCpp& pln = (a.kind == GeomAbs_Plane) ? a : b;
        if (std::abs(cyl.dir.Dot(pln.dir)) >= 1e-3) {
            return 0.0;
        }
        const double d_ax = std::abs(gp_Vec(pln.loc, cyl.loc).Dot(gp_Vec(pln.dir)));
        if (d_ax <= cyl.radius + 1e-9) {
            return 0.0;
        }
        const double gap = d_ax - cyl.radius;
        if (gap > 1e-9 && gap < upper_bound_mm && bb_dist <= gap + 1e-3) {
            return gap;
        }
        return 0.0;
    }

    if (a.kind == GeomAbs_Cone && b.kind == GeomAbs_Cone) {
        if (std::abs(a.dir.Dot(b.dir)) <= 0.9999) {
            return 0.0;
        }
        gp_Vec diff(a.loc, b.loc);
        gp_Vec ax(a.dir);
        gp_Vec perp = diff - ax * diff.Dot(ax);
        if (perp.Magnitude() > 1e-4) {
            return 0.0;
        }
        const double sa_a = std::abs(a.semi_angle);
        const double sa_b = std::abs(b.semi_angle);
        if (std::abs(sa_a - sa_b) > 1e-4) {
            return 0.0;
        }
        // Evaluate perpendicular clearance between parallel coaxial cones at midpoint of overlap.
        gp_Pnt mid(
            0.25 * (a.bmin[0] + a.bmax[0] + b.bmin[0] + b.bmax[0]),
            0.25 * (a.bmin[1] + a.bmax[1] + b.bmin[1] + b.bmax[1]),
            0.25 * (a.bmin[2] + a.bmax[2] + b.bmin[2] + b.bmax[2]));
        const double ta = gp_Vec(a.loc, mid).Dot(gp_Vec(a.dir));
        const double tb = gp_Vec(b.loc, mid).Dot(gp_Vec(b.dir));
        const double ra = a.radius + ta * std::tan(a.semi_angle);
        const double rb = b.radius + tb * std::tan(b.semi_angle);
        const double gap = std::abs(std::abs(ra) - std::abs(rb)) * std::cos(sa_a);
        if (gap > 1e-9 && gap < upper_bound_mm && bb_dist <= gap + 1e-3) {
            return gap;
        }
        return 0.0;
    }

    return 0.0;
}

static void accumulate_shape_tolerance_metrics(
    const TopoDS_Shape& shape,
    Bnd_Box& io_bbox,
    double& io_min_edge_len,
    double& io_max_existing_tol) {
    if (shape.IsNull()) {
        return;
    }
    BRepBndLib::Add(shape, io_bbox, Standard_False);
    TopTools_IndexedMapOfShape vertices, edges, faces;
    TopExp::MapShapes(shape, TopAbs_VERTEX, vertices);
    TopExp::MapShapes(shape, TopAbs_EDGE, edges);
    TopExp::MapShapes(shape, TopAbs_FACE, faces);

    for (int i = 1; i <= vertices.Extent(); ++i) {
        double t = BRep_Tool::Tolerance(TopoDS::Vertex(vertices(i)));
        if (std::isfinite(t) && t > io_max_existing_tol) {
            io_max_existing_tol = t;
        }
    }
    for (int i = 1; i <= edges.Extent(); ++i) {
        const TopoDS_Edge& e = TopoDS::Edge(edges(i));
        double t = BRep_Tool::Tolerance(e);
        if (std::isfinite(t) && t > io_max_existing_tol) {
            io_max_existing_tol = t;
        }
        if (BRep_Tool::Degenerated(e)) {
            continue;
        }
        GProp_GProps ep;
        BRepGProp::LinearProperties(e, ep);
        double elen = std::abs(ep.Mass());
        if (std::isfinite(elen) && elen > 1e-9 && elen < io_min_edge_len) {
            io_min_edge_len = elen;
        }
    }
    for (int i = 1; i <= faces.Extent(); ++i) {
        double t = BRep_Tool::Tolerance(TopoDS::Face(faces(i)));
        if (std::isfinite(t) && t > io_max_existing_tol) {
            io_max_existing_tol = t;
        }
    }
}

static GeometryTolerancePolicyCpp compute_geometry_tolerance_policy(
    const TopoDS_Shape& a,
    const TopoDS_Shape* b_single,
    const TopTools_ListOfShape* b_list) {
    GeometryTolerancePolicyCpp pol;
    Bnd_Box bb;
    double min_edge = std::numeric_limits<double>::infinity();
    double max_tol = 1e-7;

    accumulate_shape_tolerance_metrics(a, bb, min_edge, max_tol);
    if (b_single != nullptr && !b_single->IsNull()) {
        accumulate_shape_tolerance_metrics(*b_single, bb, min_edge, max_tol);
    }
    if (b_list != nullptr) {
        for (TopTools_ListOfShape::Iterator it(*b_list); it.More(); it.Next()) {
            accumulate_shape_tolerance_metrics(it.Value(), bb, min_edge, max_tol);
        }
    }

    double scale = 1.0;
    if (!bb.IsVoid()) {
        double xmin = 0.0, ymin = 0.0, zmin = 0.0, xmax = 0.0, ymax = 0.0, zmax = 0.0;
        bb.Get(xmin, ymin, zmin, xmax, ymax, zmax);
        double diag = std::sqrt(
            (xmax - xmin) * (xmax - xmin) +
            (ymax - ymin) * (ymax - ymin) +
            (zmax - zmin) * (zmax - zmin));
        if (std::isfinite(diag) && diag > 1e-9) {
            scale = diag;
        }
    }
    if (!std::isfinite(min_edge)) {
        min_edge = scale;
    }

    // 1. Detect microscopic non-zero inter-shape separation gaps (e.g. 0.2 um = 2e-4 mm)
    //    across BOTH binary (`b_single`) AND batch (`b_list`) Booleans.
    double min_gap_guard = 0.0;
    auto record_gap = [&](double g) {
        if (std::isfinite(g) && g > 1e-9) {
            if (min_gap_guard <= 0.0 || g < min_gap_guard) {
                min_gap_guard = g;
            }
        }
    };
    auto check_gap_against = [&](const TopoDS_Shape& tool_s) {
        if (tool_s.IsNull() || a.IsNull()) {
            return;
        }
        try {
            BRepExtrema_DistShapeShape dist(a, tool_s);
            if (dist.IsDone() && dist.NbSolution() > 0) {
                const double d = dist.Value();
                if (std::isfinite(d) && d > 1e-9 && d < 1e-2) {
                    record_gap(d);
                }
            }
        } catch (const Standard_Failure&) {
        }
    };
    if (b_single != nullptr) {
        check_gap_against(*b_single);
    } else if (b_list != nullptr) {
        for (TopTools_ListOfShape::Iterator it(*b_list); it.More(); it.Next()) {
            check_gap_against(it.Value());
        }
    }

    // 2. Local thin-wall / non-adjacent analytical face-pair clearance scan (works even when
    //    `BRepExtrema_DistShapeShape == 0.0` on intersecting/touching Booleans!).
    //    Detects intra-shape thin walls (e.g. existing 0.25 mm collet sleeve) AND inter-shape
    //    thin walls/clearances created by the Boolean (e.g. coaxial OD/ID cut, thin planar web).
    constexpr double kLocalThinWallUpperMm = 2.5;
    constexpr size_t kMaxPairChecks = 32768;
    size_t pair_checks = 0;
    std::vector<AnalyticalFaceDescCpp> faces_a;
    extract_analytical_faces(a, faces_a, 192);

    auto scan_intra = [&](const std::vector<AnalyticalFaceDescCpp>& fs) {
        for (size_t i = 0; i < fs.size() && pair_checks < kMaxPairChecks; ++i) {
            for (size_t j = i + 1; j < fs.size() && pair_checks < kMaxPairChecks; ++j) {
                ++pair_checks;
                const double upper =
                    (min_gap_guard > 0.0) ? std::min(kLocalThinWallUpperMm, min_gap_guard) : kLocalThinWallUpperMm;
                const double g = analytical_face_pair_clearance(fs[i], fs[j], upper);
                if (g > 0.0) {
                    record_gap(g);
                }
            }
        }
    };
    auto scan_inter = [&](const std::vector<AnalyticalFaceDescCpp>& fs_a,
                          const std::vector<AnalyticalFaceDescCpp>& fs_b) {
        for (size_t i = 0; i < fs_a.size() && pair_checks < kMaxPairChecks; ++i) {
            for (size_t j = 0; j < fs_b.size() && pair_checks < kMaxPairChecks; ++j) {
                ++pair_checks;
                const double upper =
                    (min_gap_guard > 0.0) ? std::min(kLocalThinWallUpperMm, min_gap_guard) : kLocalThinWallUpperMm;
                const double g = analytical_face_pair_clearance(fs_a[i], fs_b[j], upper);
                if (g > 0.0) {
                    record_gap(g);
                }
            }
        }
    };

    scan_intra(faces_a);
    if (b_single != nullptr && !b_single->IsNull() && pair_checks < kMaxPairChecks) {
        std::vector<AnalyticalFaceDescCpp> faces_b;
        extract_analytical_faces(*b_single, faces_b, 192);
        scan_intra(faces_b);
        scan_inter(faces_a, faces_b);
    } else if (b_list != nullptr && pair_checks < kMaxPairChecks) {
        for (TopTools_ListOfShape::Iterator it(*b_list);
             it.More() && pair_checks < kMaxPairChecks;
             it.Next()) {
            if (it.Value().IsNull()) {
                continue;
            }
            std::vector<AnalyticalFaceDescCpp> faces_b;
            extract_analytical_faces(it.Value(), faces_b, 96);
            scan_intra(faces_b);
            scan_inter(faces_a, faces_b);
        }
    }

    const double feature_cap = std::max(1e-8, 0.25 * min_edge);
    const double scale_cap = std::clamp(scale * 1e-6, 1e-8, 5e-4);
    const double existing_cap = std::min(5e-4, std::max(scale_cap, max_tol * 2.0));
    double max_allowed = std::min(feature_cap, existing_cap);
    if (min_gap_guard > 0.0) {
        // Never exceed 25% of a sub-micron gap, and tighten proportionally on thin walls
        // (0.05..2.5 mm) so long-edged thin walls are never exposed to oversized fuzzy budgets.
        const double gap_hard_cap = 0.25 * min_gap_guard;
        const double gap_wall_cap = std::max(1e-6, 5e-4 * min_gap_guard);
        max_allowed = std::min(max_allowed, std::min(gap_hard_cap, gap_wall_cap));
    }
    max_allowed = std::max(1e-8, max_allowed);

    const double stage1 = std::min(max_allowed, std::max(1e-7, std::min(max_tol, 1e-5)));
    const double stage2 = std::min(max_allowed, std::max(stage1 * 5.0, max_allowed * 0.25));
    const double stage3 = max_allowed;

    pol.model_scale_mm = scale;
    pol.min_edge_length_mm = min_edge;
    pol.max_existing_tol_mm = max_tol;
    pol.min_gap_guard_mm = min_gap_guard;
    pol.max_allowed_fuzzy_mm = max_allowed;
    pol.stage_fuzzies[0] = stage1;
    pol.stage_fuzzies[1] = stage2;
    pol.stage_fuzzies[2] = stage3;
    return pol;
}

static ShapeFixBudgetCpp compute_shape_fix_budget_from_policy(
    const GeometryTolerancePolicyCpp& pol) {
    ShapeFixBudgetCpp b;
    b.model_scale_mm = pol.model_scale_mm;
    const double max_tol = std::clamp(pol.max_allowed_fuzzy_mm, 1e-8, 5e-4);
    const double base_prec = std::clamp(pol.model_scale_mm * 1e-7, 1e-7, 1e-5);
    const double prec = std::min(max_tol, base_prec);
    b.precision_mm = prec;
    b.min_tol_mm = std::min(prec, 1e-7);
    b.max_tol_mm = max_tol;
    return b;
}

static ShapeFixBudgetCpp compute_shape_fix_budget_for_shape(const TopoDS_Shape& shape) {
    const GeometryTolerancePolicyCpp pol = compute_geometry_tolerance_policy(shape, nullptr, nullptr);
    return compute_shape_fix_budget_from_policy(pol);
}

template <typename FixTool>
static void apply_shape_fix_budget(const Handle(FixTool)& tool, const ShapeFixBudgetCpp& b) {
    if (tool.IsNull()) {
        return;
    }
    tool->SetPrecision(b.precision_mm);
    tool->SetMinTolerance(b.min_tol_mm);
    tool->SetMaxTolerance(b.max_tol_mm);
}

static gp_Pnt shape_bbox_center_safe(const TopoDS_Shape& s) {
    if (s.IsNull()) {
        return gp_Pnt(0.0, 0.0, 0.0);
    }
    Bnd_Box bb;
    BRepBndLib::Add(s, bb, Standard_False);
    if (!bb.IsVoid()) {
        double x0 = 0.0, y0 = 0.0, z0 = 0.0, x1 = 0.0, y1 = 0.0, z1 = 0.0;
        bb.Get(x0, y0, z0, x1, y1, z1);
        const double cx = 0.5 * (x0 + x1);
        const double cy = 0.5 * (y0 + y1);
        const double cz = 0.5 * (z0 + z1);
        if (std::isfinite(cx) && std::isfinite(cy) && std::isfinite(cz)) {
            return gp_Pnt(cx, cy, cz);
        }
    }
    return gp_Pnt(0.0, 0.0, 0.0);
}

// Computes an integer-snapped floating-origin shift vector `out_shift` (mm) whenever the
// combined bounding box sits far from the world origin (`> 1000 mm` and `> 2 * diagonal`),
// preventing IEEE-754 O(||P||^2) cancellation inside OCCT's quadratic surface intersector
// (`IntPatch` / `IntAna_IntQuadQuad` / `BOPAlgo_PaveFiller`) at large world coordinates.
static bool compute_floating_origin_shift(
    const TopoDS_Shape& a,
    const TopoDS_Shape* b_single,
    const TopTools_ListOfShape* b_list,
    gp_Vec& out_shift) {
    Bnd_Box bb;
    if (!a.IsNull()) {
        BRepBndLib::Add(a, bb, Standard_False);
    }
    if (b_single != nullptr && !b_single->IsNull()) {
        BRepBndLib::Add(*b_single, bb, Standard_False);
    }
    if (b_list != nullptr) {
        for (TopTools_ListOfShape::Iterator it(*b_list); it.More(); it.Next()) {
            if (!it.Value().IsNull()) {
                BRepBndLib::Add(it.Value(), bb, Standard_False);
            }
        }
    }
    if (bb.IsVoid()) {
        return false;
    }
    double x0 = 0.0, y0 = 0.0, z0 = 0.0, x1 = 0.0, y1 = 0.0, z1 = 0.0;
    bb.Get(x0, y0, z0, x1, y1, z1);
    if (!std::isfinite(x0) || !std::isfinite(x1) ||
        !std::isfinite(y0) || !std::isfinite(y1) ||
        !std::isfinite(z0) || !std::isfinite(z1)) {
        return false;
    }
    const double cx = 0.5 * (x0 + x1);
    const double cy = 0.5 * (y0 + y1);
    const double cz = 0.5 * (z0 + z1);
    const double dx = x1 - x0;
    const double dy = y1 - y0;
    const double dz = z1 - z0;
    const double diag = std::sqrt(dx * dx + dy * dy + dz * dz);
    const double dist = std::sqrt(cx * cx + cy * cy + cz * cz);
    if (!std::isfinite(dist) || !std::isfinite(diag)) {
        return false;
    }
    if (dist <= 1000.0 || dist <= 2.0 * std::max(diag, 1.0)) {
        return false;
    }
    // Snap to exact integer mm so `-shift` followed by `+shift` is exact in IEEE-754 f64.
    out_shift = gp_Vec(std::round(cx), std::round(cy), std::round(cz));
    return out_shift.Magnitude() > 1000.0;
}

static TopoDS_Shape translate_shape_exact(
    const TopoDS_Shape& src,
    const gp_Vec& delta,
    std::vector<uint32_t>* out_src_to_dst_face_ids = nullptr) {
    gp_Trsf tr;
    tr.SetTranslation(delta);
    BRepBuilderAPI_Transform xform(src, tr, Standard_True);
    if (!xform.IsDone() || xform.Shape().IsNull()) {
        throw std::runtime_error("E_OPERATION_FAILED|Floating-origin BRepBuilderAPI_Transform failed");
    }
    TopoDS_Shape out = xform.Shape();
    if (out_src_to_dst_face_ids != nullptr) {
        TopTools_IndexedMapOfShape in_faces, out_faces;
        TopExp::MapShapes(src, TopAbs_FACE, in_faces);
        TopExp::MapShapes(out, TopAbs_FACE, out_faces);
        out_src_to_dst_face_ids->assign(static_cast<size_t>(in_faces.Extent()) + 1, 0);
        for (int i = 1; i <= in_faces.Extent(); ++i) {
            const TopTools_ListOfShape& mods = xform.Modified(in_faces(i));
            int oid = 0;
            for (TopTools_ListOfShape::Iterator it(mods); it.More(); it.Next()) {
                int idx = out_faces.FindIndex(it.Value());
                if (idx >= 1) {
                    oid = idx;
                    break;
                }
            }
            if (oid == 0) {
                oid = out_faces.FindIndex(in_faces(i));
            }
            if (oid == 0 && in_faces.Extent() == out_faces.Extent()) {
                oid = i;
            }
            (*out_src_to_dst_face_ids)[static_cast<size_t>(i)] = static_cast<uint32_t>(oid);
        }
    }
    return out;
}

static std::vector<uint32_t> invert_face_id_map(
    const std::vector<uint32_t>& src_to_dst,
    size_t dst_face_count) {
    std::vector<uint32_t> inv(dst_face_count + 1, 0);
    for (size_t src_id = 1; src_id < src_to_dst.size(); ++src_id) {
        const uint32_t dst_id = src_to_dst[src_id];
        if (dst_id >= 1 && dst_id <= dst_face_count) {
            inv[dst_id] = static_cast<uint32_t>(src_id);
        }
    }
    return inv;
}

static void remap_handle_after_floating_origin(
    ShapeHandle& res,
    const TopoDS_Shape& world_shape,
    const std::vector<uint32_t>& res_to_world,
    const std::vector<uint32_t>& local_a_to_orig_a,
    const std::vector<uint32_t>& local_b_to_orig_b) {
    res.shape = world_shape;
    std::vector<FaceHistoryRecordCpp> remapped_hist;
    remapped_hist.reserve(res.face_history.size());
    for (const auto& entry : res.face_history) {
        if (entry.out_face_id == 0 || entry.out_face_id >= res_to_world.size()) {
            continue;
        }
        const uint32_t w_out = res_to_world[entry.out_face_id];
        if (w_out == 0) {
            continue;
        }
        uint32_t orig_src = entry.source_id;
        if (entry.role == 7) {
            if (entry.source_id == 0 || entry.source_id >= local_a_to_orig_a.size() ||
                local_a_to_orig_a[entry.source_id] == 0) {
                continue;
            }
            orig_src = local_a_to_orig_a[entry.source_id];
        } else if (entry.role == 8) {
            if (entry.source_id == 0 || entry.source_id >= local_b_to_orig_b.size() ||
                local_b_to_orig_b[entry.source_id] == 0) {
                continue;
            }
            orig_src = local_b_to_orig_b[entry.source_id];
        }
        remapped_hist.push_back({w_out, entry.role, orig_src, entry.split_index});
    }
    res.face_history = std::move(remapped_hist);

    std::vector<uint32_t> remapped_del_a;
    remapped_del_a.reserve(res.deleted_a_faces.size());
    for (uint32_t lid : res.deleted_a_faces) {
        if (lid >= 1 && lid < local_a_to_orig_a.size() && local_a_to_orig_a[lid] != 0) {
            remapped_del_a.push_back(local_a_to_orig_a[lid]);
        }
    }
    res.deleted_a_faces = std::move(remapped_del_a);

    std::vector<uint32_t> remapped_del_b;
    remapped_del_b.reserve(res.deleted_b_faces.size());
    for (uint32_t lid : res.deleted_b_faces) {
        if (lid >= 1 && lid < local_b_to_orig_b.size() && local_b_to_orig_b[lid] != 0) {
            remapped_del_b.push_back(local_b_to_orig_b[lid]);
        }
    }
    res.deleted_b_faces = std::move(remapped_del_b);
}

struct ShapePreservationSnapshotCpp {
    int solid_count = 0;
    bool all_solids_positive = true;
    double volume_mm3 = 0.0;
    double abs_volume_mm3 = 0.0;
    double surface_area_mm2 = 0.0;
    double total_edge_len_mm = 0.0;
    double max_tol_mm = 1e-7;
    double scale_mm = 1.0;
    double bmin[3] = {0.0, 0.0, 0.0};
    double bmax[3] = {0.0, 0.0, 0.0};
    bool has_bbox = false;
};

static ShapePreservationSnapshotCpp capture_preservation_snapshot(
    const TopoDS_Shape& shape,
    double min_solid_vol_floor = 1e-12) {
    ShapePreservationSnapshotCpp snap;
    if (shape.IsNull()) {
        snap.all_solids_positive = false;
        return snap;
    }
    const gp_Pnt ref_pt = shape_bbox_center_safe(shape);
    for (TopExp_Explorer exp(shape, TopAbs_SOLID); exp.More(); exp.Next()) {
        snap.solid_count++;
        GProp_GProps sp(ref_pt);
        BRepGProp::VolumeProperties(exp.Current(), sp);
        const double sv = sp.Mass();
        if (!std::isfinite(sv)) {
            snap.all_solids_positive = false;
            continue;
        }
        snap.volume_mm3 += sv;
        snap.abs_volume_mm3 += std::abs(sv);
        if (sv < min_solid_vol_floor) {
            snap.all_solids_positive = false;
        }
    }

    GProp_GProps ap;
    BRepGProp::SurfaceProperties(shape, ap);
    if (std::isfinite(ap.Mass())) {
        snap.surface_area_mm2 = std::abs(ap.Mass());
    }

    TopTools_IndexedMapOfShape vertices, edges, faces;
    TopExp::MapShapes(shape, TopAbs_VERTEX, vertices);
    TopExp::MapShapes(shape, TopAbs_EDGE, edges);
    TopExp::MapShapes(shape, TopAbs_FACE, faces);
    for (int i = 1; i <= vertices.Extent(); ++i) {
        const double t = BRep_Tool::Tolerance(TopoDS::Vertex(vertices(i)));
        if (std::isfinite(t) && t > snap.max_tol_mm) {
            snap.max_tol_mm = t;
        }
    }
    for (int i = 1; i <= edges.Extent(); ++i) {
        const TopoDS_Edge& e = TopoDS::Edge(edges(i));
        const double t = BRep_Tool::Tolerance(e);
        if (std::isfinite(t) && t > snap.max_tol_mm) {
            snap.max_tol_mm = t;
        }
        if (BRep_Tool::Degenerated(e)) {
            continue;
        }
        GProp_GProps ep;
        BRepGProp::LinearProperties(e, ep);
        const double el = std::abs(ep.Mass());
        if (std::isfinite(el) && el > 0.0) {
            snap.total_edge_len_mm += el;
        }
    }
    for (int i = 1; i <= faces.Extent(); ++i) {
        const double t = BRep_Tool::Tolerance(TopoDS::Face(faces(i)));
        if (std::isfinite(t) && t > snap.max_tol_mm) {
            snap.max_tol_mm = t;
        }
    }

    Bnd_Box bb;
    BRepBndLib::AddOptimal(shape, bb, Standard_False, Standard_False);
    if (bb.IsVoid()) {
        BRepBndLib::Add(shape, bb, Standard_False);
    }
    if (!bb.IsVoid()) {
        bb.Get(snap.bmin[0], snap.bmin[1], snap.bmin[2],
               snap.bmax[0], snap.bmax[1], snap.bmax[2]);
        if (std::isfinite(snap.bmin[0]) && std::isfinite(snap.bmax[0]) &&
            std::isfinite(snap.bmin[1]) && std::isfinite(snap.bmax[1]) &&
            std::isfinite(snap.bmin[2]) && std::isfinite(snap.bmax[2])) {
            snap.has_bbox = true;
            const double dx = snap.bmax[0] - snap.bmin[0];
            const double dy = snap.bmax[1] - snap.bmin[1];
            const double dz = snap.bmax[2] - snap.bmin[2];
            const double diag = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (std::isfinite(diag) && diag > 1e-9) {
                snap.scale_mm = diag;
            }
        }
    }
    return snap;
}

static bool check_shape_preservation(
    const ShapePreservationSnapshotCpp& before,
    const ShapePreservationSnapshotCpp& after,
    double budget_tol_mm,
    bool allow_sign_flip = false) {
    if (after.solid_count <= 0 || !after.all_solids_positive) {
        return false;
    }
    if (before.solid_count > 0 && after.solid_count != before.solid_count) {
        return false;
    }

    const double tau = std::max({budget_tol_mm, before.max_tol_mm, 1e-6});
    const double v_ref = allow_sign_flip ? before.abs_volume_mm3 : before.volume_mm3;
    const double v_new = after.volume_mm3;
    if (!std::isfinite(v_new) || v_new <= 1e-12) {
        return false;
    }

    // 1. Tolerance inflation gate: healing/unification must NEVER balloon B-Rep tolerances
    //    past the policy budget to mask a large geometric defect.
    const double max_allowed_post_tol = std::max(budget_tol_mm, before.max_tol_mm * 1.1 + 1e-7);
    if (after.max_tol_mm > max_allowed_post_tol) {
        return false;
    }

    // 2. Bounding-box shift gate: bounded by tolerance budget + tiny scale numerical floor.
    if (before.has_bbox && after.has_bbox) {
        const double bbox_tol = std::max(1e-5, 10.0 * tau + 1e-5 * before.scale_mm);
        for (int k = 0; k < 3; ++k) {
            if (std::abs(after.bmin[k] - before.bmin[k]) > bbox_tol ||
                std::abs(after.bmax[k] - before.bmax[k]) > bbox_tol) {
                return false;
            }
        }
    }

    // 3. Volume delta gate: physically bounded by surface-boundary tolerance sweep
    //    (2 * A_before * tau) plus a tight 5e-5 (0.005%) quadrature floor — protects small
    //    genuine holes (< 0.5% of part volume) from silent erasure!
    if (std::isfinite(v_ref) && v_ref > 1e-12) {
        const double vol_budget =
            std::max(1e-12, 2.0 * before.surface_area_mm2 * tau + 5e-5 * v_ref);
        if (std::abs(v_new - v_ref) > vol_budget) {
            return false;
        }
    }

    // 4. Surface-area delta gate: physically bounded by edge-perimeter tolerance sweep
    //    (2 * L_edges * tau) plus a tight 2e-4 (0.02%) quadrature floor — catches even
    //    tiny Ø1.5 mm bores / micro-grooves whose wall area vastly exceeds edge-sweep noise!
    if (before.surface_area_mm2 > 1e-10 && after.surface_area_mm2 > 0.0) {
        const double area_budget =
            std::max(1e-10, 2.0 * before.total_edge_len_mm * tau + 2e-4 * before.surface_area_mm2);
        if (std::abs(after.surface_area_mm2 - before.surface_area_mm2) > area_budget) {
            return false;
        }
    }

    return true;
}

static std::unique_ptr<ShapeHandle> finalize_solid(
    const TopoDS_Shape& in,
    const char* op,
    Handle(BRepTools_History)* out_fix_hist = nullptr) {
    try {
        if (in.IsNull()) {
            throw std::runtime_error(std::string("E_NULL_SHAPE|") + op + ": Ergebnis ist leer");
        }
        TopoDS_Shape s = in;
        Handle(BRepTools_History) fix_hist;
        BRepCheck_Analyzer analyzer(s);
        if (!analyzer.IsValid()) {
            const ShapeFixBudgetCpp budget = compute_shape_fix_budget_for_shape(s);
            const ShapePreservationSnapshotCpp before_snap = capture_preservation_snapshot(s, 1e-12);
            Handle(ShapeFix_Shape) fix = new ShapeFix_Shape(s);
            apply_shape_fix_budget(fix, budget);
            fix->Perform();
            s = fix->Shape();
            if (s.IsNull()) {
                throw std::runtime_error(
                    std::string("E_INVALID_SHAPE|") + op + ": ungültige B-Rep-Geometrie (BRepCheck)");
            }
            BRepCheck_Analyzer recheck(s);
            if (!recheck.IsValid()) {
                throw std::runtime_error(
                    std::string("E_INVALID_SHAPE|") + op + ": ungültige B-Rep-Geometrie (BRepCheck)");
            }
            const ShapePreservationSnapshotCpp after_snap = capture_preservation_snapshot(s, 1e-12);
            const double max_allowed_post_tol =
                std::max(budget.max_tol_mm, before_snap.max_tol_mm * 1.1 + 1e-7);
            if (after_snap.max_tol_mm > max_allowed_post_tol) {
                throw std::runtime_error(
                    std::string("E_INVALID_SHAPE|") + op +
                    ": ShapeFix überschritt Toleranzbudget (B-Rep-Defekt nicht still maskierbar)");
            }
            if (before_snap.solid_count > 0 &&
                before_snap.abs_volume_mm3 > 1e-6 &&
                after_snap.all_solids_positive &&
                !check_shape_preservation(before_snap, after_snap, budget.max_tol_mm, true)) {
                throw std::runtime_error(
                    std::string("E_INVALID_SHAPE|") + op +
                    ": ShapeFix verletzte Volumen-/Flächen-/Solid-Erhaltung");
            }
            if (!fix->Context().IsNull()) {
                fix_hist = fix->Context()->History();
            }
        }

        const gp_Pnt vol_ref = shape_bbox_center_safe(s);
        int num_solids = 0;
        int neg_solids = 0;
        for (TopExp_Explorer exp(s, TopAbs_SOLID); exp.More(); exp.Next()) {
            num_solids++;
            GProp_GProps sp(vol_ref);
            BRepGProp::VolumeProperties(exp.Current(), sp);
            if (std::isfinite(sp.Mass()) && sp.Mass() < -1e-6) {
                neg_solids++;
            }
        }
        if (num_solids == 0) {
            throw std::runtime_error(std::string("E_NO_SOLID|") + op + ": kein Volumenkörper");
        }

        GProp_GProps vprops(vol_ref);
        BRepGProp::VolumeProperties(s, vprops);
        if (neg_solids > 0) {
            const ShapeFixBudgetCpp orient_budget = compute_shape_fix_budget_for_shape(s);
            if (num_solids == 1) {
                // Fix inverted (negative-volume) orientation on a single solid, e.g. after mirror transforms.
                const ShapePreservationSnapshotCpp pre_orient = capture_preservation_snapshot(s, 1e-12);
                Handle(ShapeFix_Shape) fix_orient = new ShapeFix_Shape(s);
                apply_shape_fix_budget(fix_orient, orient_budget);
                fix_orient->Perform();
                TopoDS_Shape fixed = fix_orient->Shape();
                if (!fixed.IsNull() && BRepCheck_Analyzer(fixed).IsValid()) {
                    const ShapePreservationSnapshotCpp post_orient =
                        capture_preservation_snapshot(fixed, 1e-12);
                    if (check_shape_preservation(pre_orient, post_orient, orient_budget.max_tol_mm, true) &&
                        post_orient.volume_mm3 > 1e-6) {
                        s = fixed;
                        BRepGProp::VolumeProperties(s, vprops);
                        if (!fix_orient->Context().IsNull()) {
                            Handle(BRepTools_History) h2 = fix_orient->Context()->History();
                            if (!h2.IsNull()) {
                                if (fix_hist.IsNull()) {
                                    fix_hist = h2;
                                } else {
                                    Handle(BRepTools_History) merged = new BRepTools_History();
                                    merged->Merge(fix_hist);
                                    merged->Merge(h2);
                                    fix_hist = merged;
                                }
                            }
                        }
                    }
                }
                if (std::isfinite(vprops.Mass()) && vprops.Mass() < -1e-6) {
                    s.Reverse();
                    BRepGProp::VolumeProperties(s, vprops);
                    if (!BRepCheck_Analyzer(s).IsValid()) {
                        throw std::runtime_error(
                            std::string("E_INVALID_SHAPE|") + op + ": Orientierungskorrektur erzeugte ungültige B-Rep-Geometrie");
                    }
                }
            } else {
                // Compound with multiple solids: re-orient ONLY the inverted solids individually
                // so positively-oriented sibling solids are never flipped inside-out.
                BRep_Builder builder;
                TopoDS_Compound comp;
                builder.MakeCompound(comp);
                for (TopExp_Explorer exp(s, TopAbs_SOLID); exp.More(); exp.Next()) {
                    TopoDS_Shape sol = exp.Current();
                    GProp_GProps sp;
                    BRepGProp::VolumeProperties(sol, sp);
                    if (std::isfinite(sp.Mass()) && sp.Mass() < -1e-6) {
                        const ShapePreservationSnapshotCpp pre_sol =
                            capture_preservation_snapshot(sol, 1e-12);
                        Handle(ShapeFix_Shape) fix_sol = new ShapeFix_Shape(sol);
                        apply_shape_fix_budget(fix_sol, orient_budget);
                        fix_sol->Perform();
                        TopoDS_Shape fixed_sol = fix_sol->Shape();
                        if (!fixed_sol.IsNull() && BRepCheck_Analyzer(fixed_sol).IsValid()) {
                            const ShapePreservationSnapshotCpp post_sol =
                                capture_preservation_snapshot(fixed_sol, 1e-12);
                            if (check_shape_preservation(
                                    pre_sol, post_sol, orient_budget.max_tol_mm, true) &&
                                post_sol.volume_mm3 > 1e-6) {
                                sol = fixed_sol;
                            } else {
                                sol.Reverse();
                            }
                        } else {
                            sol.Reverse();
                        }
                    }
                    builder.Add(comp, sol);
                }
                if (!BRepCheck_Analyzer(comp).IsValid()) {
                    throw std::runtime_error(
                        std::string("E_INVALID_SHAPE|") + op + ": ungültige Compound-Orientierung (BRepCheck)");
                }
                s = comp;
                BRepGProp::VolumeProperties(s, vprops);
            }
        }
        if (!std::isfinite(vprops.Mass()) || vprops.Mass() < 1e-6) {
            throw std::runtime_error(std::string("E_ZERO_VOLUME|") + op + ": Volumen ist null oder negativ");
        }
        if (out_fix_hist != nullptr) {
            *out_fix_hist = fix_hist;
        }
        return std::make_unique<ShapeHandle>(s);
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(
            std::string("E_OPERATION_FAILED|") + op + " finalize_solid error: " + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error(
            std::string("E_OPERATION_FAILED|") + op + " finalize_solid unknown C++ exception");
    }
}

static void attach_prism_history(
    ShapeHandle& out,
    BRepPrimAPI_MakePrism& prism,
    const TopoDS_Shape& profile_shape,
    const Handle(BRepTools_History)& fix_hist = Handle(BRepTools_History)());
static void attach_revolve_history(
    ShapeHandle& out,
    BRepPrimAPI_MakeRevol& revol,
    const TopoDS_Wire& wire,
    const Handle(BRepTools_History)& fix_hist = Handle(BRepTools_History)());
static void attach_identity_history(ShapeHandle& out) {
    out.face_history.clear();
    out.deleted_a_faces.clear();
    out.deleted_b_faces.clear();
    if (out.shape.IsNull()) return;
    TopTools_IndexedMapOfShape out_faces;
    TopExp::MapShapes(out.shape, TopAbs_FACE, out_faces);
    for (int i = 1; i <= out_faces.Extent(); ++i) {
        uint32_t fid = static_cast<uint32_t>(i);
        out.face_history.push_back({fid, 7, fid, 0}); // FromInputA 1:1
    }
}
static void attach_loft_history(
    ShapeHandle& out,
    BRepOffsetAPI_ThruSections& loft,
    const std::vector<TopoDS_Wire>& wires,
    const Handle(BRepTools_History)& fix_hist = Handle(BRepTools_History)()) {
    out.face_history.clear();
    out.deleted_a_faces.clear();
    out.deleted_b_faces.clear();
    if (out.shape.IsNull()) return;
    TopTools_IndexedMapOfShape out_faces;
    TopExp::MapShapes(out.shape, TopAbs_FACE, out_faces);
    if (out_faces.IsEmpty()) return;
    std::vector<bool> recorded(static_cast<size_t>(out_faces.Extent()) + 1, false);
    auto record_shape = [&](const TopoDS_Shape& s, uint8_t role_code, uint32_t src_id) {
        if (s.IsNull()) return;
        std::vector<uint32_t> fids;
        collect_resolved_face_ids(s, out_faces, fix_hist, fids);
        uint32_t split_idx = 0;
        for (uint32_t fid : fids) {
            if (fid >= 1 && fid < recorded.size() && !recorded[fid]) {
                recorded[fid] = true;
                out.face_history.push_back({fid, role_code, src_id, split_idx++});
            }
        }
    };
    record_shape(loft.FirstShape(), 1, 0); // CapBottom
    record_shape(loft.LastShape(), 2, 0);  // CapTop
    uint32_t max_edge_src = 0;
    const size_t wire_limit = wires.size() > 1 ? (wires.size() - 1) : wires.size();
    for (size_t wi = 0; wi < wire_limit; ++wi) {
        TopTools_IndexedMapOfShape wire_edges;
        TopExp::MapShapes(wires[wi], TopAbs_EDGE, wire_edges);
        for (int ei = 1; ei <= wire_edges.Extent(); ++ei) {
            const uint32_t src_id = static_cast<uint32_t>(ei);
            if (src_id > max_edge_src) max_edge_src = src_id;
            const TopTools_ListOfShape& gen = loft.Generated(wire_edges(ei));
            uint32_t split_idx = 0;
            for (TopTools_ListOfShape::Iterator it(gen); it.More(); it.Next()) {
                std::vector<uint32_t> fids;
                collect_resolved_face_ids(it.Value(), out_faces, fix_hist, fids);
                for (uint32_t fid : fids) {
                    if (fid >= 1 && fid < recorded.size() && !recorded[fid]) {
                        recorded[fid] = true;
                        out.face_history.push_back({fid, 3, src_id, split_idx++});
                    }
                }
            }
        }
    }
    // Capture any compatibility-subdivided side faces (e.g. vertex-generated facets when section vertex counts differ).
    uint32_t extra_src = max_edge_src + 1;
    for (int i = 1; i <= out_faces.Extent(); ++i) {
        uint32_t fid = static_cast<uint32_t>(i);
        if (!recorded[fid]) {
            recorded[fid] = true;
            out.face_history.push_back({fid, 3, extra_src++, 0});
        }
    }
}

std::unique_ptr<ShapeHandle> make_box(
    double dx, double dy, double dz,
    double ox, double oy, double oz) {
    OcctScopedLock lock(g_occt_kernel_mutex, "MakeBox");
    if (!is_valid_pos(dx) || !is_valid_pos(dy) || !is_valid_pos(dz) ||
        !is_valid_coord(ox) || !is_valid_coord(oy) || !is_valid_coord(oz)) {
        throw std::runtime_error("E_INVALID_INPUT|Box dimensions must be finite and positive");
    }
    try {
        BRepPrimAPI_MakeBox mk(gp_Pnt(ox, oy, oz), dx, dy, dz);
        mk.Build();
        if (!mk.IsDone()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT MakeBox failed");
        }
        auto res = finalize_solid(mk.Shape(), "MakeBox");
        TopTools_IndexedMapOfShape out_faces;
        TopExp::MapShapes(res->shape, TopAbs_FACE, out_faces);
        auto record_face = [&](const TopoDS_Face& f, uint8_t role, uint32_t idx) {
            int fid = out_faces.FindIndex(f);
            if (fid >= 1) {
                res->face_history.push_back({static_cast<uint32_t>(fid), role, idx, 0});
            }
        };
        record_face(mk.BottomFace(), 1, 0); // CapBottom
        record_face(mk.TopFace(), 2, 0);    // CapTop
        record_face(mk.FrontFace(), 3, 1);  // Side 1
        record_face(mk.BackFace(), 3, 2);   // Side 2
        record_face(mk.LeftFace(), 3, 3);   // Side 3
        record_face(mk.RightFace(), 3, 4);  // Side 4
        return res;
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(std::string("E_OPERATION_FAILED|OCCT MakeBox error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in make_box");
    }
}

std::unique_ptr<ShapeHandle> make_cylinder(
    double radius, double height,
    double ox, double oy, double oz,
    double ax, double ay, double az) {
    OcctScopedLock lock(g_occt_kernel_mutex, "MakeCylinder");
    if (!is_valid_pos(radius) || !is_valid_pos(height) ||
        !is_valid_coord(ox) || !is_valid_coord(oy) || !is_valid_coord(oz) ||
        !is_valid_dir(ax, ay, az)) {
        throw std::runtime_error("E_INVALID_INPUT|Cylinder radius, height, origin, and axis must be valid");
    }
    try {
        gp_Ax2 axis(gp_Pnt(ox, oy, oz), gp_Dir(ax, ay, az));
        BRepPrimAPI_MakeCylinder mk(axis, radius, height);
        mk.Build();
        if (!mk.IsDone()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT MakeCylinder failed");
        }
        auto res = finalize_solid(mk.Shape(), "MakeCylinder");
        TopTools_IndexedMapOfShape out_faces;
        TopExp::MapShapes(res->shape, TopAbs_FACE, out_faces);
        gp_Vec ax_dir(axis.Direction());
        gp_Pnt orig_p(ox, oy, oz);
        std::vector<std::pair<double, uint32_t>> planar_caps;
        uint32_t side_idx = 1;
        for (int i = 1; i <= out_faces.Extent(); ++i) {
            const TopoDS_Face& f = TopoDS::Face(out_faces(i));
            BRepAdaptor_Surface surf(f, Standard_True);
            if (surf.GetType() == GeomAbs_Plane) {
                GProp_GProps fp;
                BRepGProp::SurfaceProperties(f, fp);
                gp_Pnt cm = fp.CentreOfMass();
                double proj = gp_Vec(orig_p, cm).Dot(ax_dir);
                planar_caps.push_back({proj, static_cast<uint32_t>(i)});
            } else {
                res->face_history.push_back({static_cast<uint32_t>(i), 3, side_idx++, 0}); // Side
            }
        }
        std::sort(planar_caps.begin(), planar_caps.end());
        if (planar_caps.size() >= 1) {
            res->face_history.push_back({planar_caps.front().second, 1, 0, 0}); // CapBottom
        }
        if (planar_caps.size() >= 2) {
            res->face_history.push_back({planar_caps.back().second, 2, 0, 0}); // CapTop
        }
        return res;
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(std::string("E_OPERATION_FAILED|OCCT MakeCylinder error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in make_cylinder");
    }
}

std::unique_ptr<ShapeHandle> extrude_polygon(
    double ox, double oy, double oz,
    double ux, double uy, double uz,
    double vx, double vy, double vz,
    double nx, double ny, double nz,
    rust::Slice<const double> pts_xy,
    double depth,
    bool symmetric) {
    OcctScopedLock lock(g_occt_kernel_mutex, "ExtrudePolygon");
    if (pts_xy.size() < 6 || (pts_xy.size() % 2) != 0) {
        throw std::runtime_error("E_INVALID_INPUT|Polygon requires at least 3 2D points");
    }
    gp_Vec u_vec, v_vec, n_vec;
    if (!std::isfinite(depth) || std::abs(depth) <= 1e-6 || std::abs(depth) > MAX_CAD_DIM ||
        !is_valid_coord(ox) || !is_valid_coord(oy) || !is_valid_coord(oz) ||
        !normalize_plane_frame(ux, uy, uz, vx, vy, vz, nx, ny, nz, u_vec, v_vec, n_vec)) {
        throw std::runtime_error("E_INVALID_INPUT|Extrude depth or plane frame is invalid");
    }
    for (size_t i = 0; i < pts_xy.size(); ++i) {
        if (!is_valid_coord(pts_xy[i])) {
            throw std::runtime_error("E_INVALID_INPUT|Polygon contains non-finite or out-of-range coordinate");
        }
    }

    try {
        double shift = symmetric ? -0.5 * depth : 0.0;
        BRepBuilderAPI_MakePolygon poly;
        size_t n_pts = pts_xy.size() / 2;
        for (size_t i = 0; i < n_pts; ++i) {
            double x = pts_xy[2 * i];
            double y = pts_xy[2 * i + 1];
            double px = ox + x * u_vec.X() + y * v_vec.X() + shift * n_vec.X();
            double py = oy + x * u_vec.Y() + y * v_vec.Y() + shift * n_vec.Y();
            double pz = oz + x * u_vec.Z() + y * v_vec.Z() + shift * n_vec.Z();
            poly.Add(gp_Pnt(px, py, pz));
        }
        poly.Close();
        if (!poly.IsDone()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT MakePolygon failed");
        }

        BRepBuilderAPI_MakeFace mk_face(poly.Wire(), true);
        if (!mk_face.IsDone()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT MakeFace from polygon failed");
        }

        gp_Vec prism_vec(n_vec.X() * depth, n_vec.Y() * depth, n_vec.Z() * depth);
        BRepPrimAPI_MakePrism prism(mk_face.Face(), prism_vec, true);
        prism.Build();
        if (!prism.IsDone()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT MakePrism failed");
        }
        Handle(BRepTools_History) fix_hist;
        auto res = finalize_solid(prism.Shape(), "ExtrudePolygon", &fix_hist);
        attach_prism_history(*res, prism, poly.Wire(), fix_hist);
        return res;
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(std::string("E_OPERATION_FAILED|OCCT ExtrudePolygon error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in extrude_polygon");
    }
}

std::unique_ptr<ShapeHandle> extrude_circle(
    double ox, double oy, double oz,
    double ux, double uy, double uz,
    double vx, double vy, double vz,
    double nx, double ny, double nz,
    double cx, double cy, double radius,
    double depth,
    bool symmetric) {
    OcctScopedLock lock(g_occt_kernel_mutex, "ExtrudeCircle");
    gp_Vec u_vec, v_vec, n_vec;
    if (!is_valid_pos(radius) || !std::isfinite(depth) || std::abs(depth) <= 1e-6 ||
        std::abs(depth) > MAX_CAD_DIM || !is_valid_coord(cx) || !is_valid_coord(cy) ||
        !is_valid_coord(ox) || !is_valid_coord(oy) || !is_valid_coord(oz) ||
        !normalize_plane_frame(ux, uy, uz, vx, vy, vz, nx, ny, nz, u_vec, v_vec, n_vec)) {
        throw std::runtime_error("E_INVALID_INPUT|Circle radius, center, depth, or plane frame is invalid");
    }

    try {
        double shift = symmetric ? -0.5 * depth : 0.0;
        gp_Pnt center(
            ox + cx * u_vec.X() + cy * v_vec.X() + shift * n_vec.X(),
            oy + cx * u_vec.Y() + cy * v_vec.Y() + shift * n_vec.Y(),
            oz + cx * u_vec.Z() + cy * v_vec.Z() + shift * n_vec.Z());
        gp_Ax2 ax2(center, gp_Dir(n_vec), gp_Dir(u_vec));
        gp_Circ circ(ax2, radius);
        TopoDS_Edge edge = BRepBuilderAPI_MakeEdge(circ);
        TopoDS_Wire wire = BRepBuilderAPI_MakeWire(edge);
        BRepBuilderAPI_MakeFace mk_face(wire, true);
        if (!mk_face.IsDone()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT MakeFace from circle failed");
        }

        gp_Vec prism_vec(n_vec.X() * depth, n_vec.Y() * depth, n_vec.Z() * depth);
        BRepPrimAPI_MakePrism prism(mk_face.Face(), prism_vec, true);
        prism.Build();
        if (!prism.IsDone()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT MakePrism (circle) failed");
        }
        Handle(BRepTools_History) fix_hist;
        auto res = finalize_solid(prism.Shape(), "ExtrudeCircle", &fix_hist);
        attach_prism_history(*res, prism, wire, fix_hist);
        return res;
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(std::string("E_OPERATION_FAILED|OCCT ExtrudeCircle error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in extrude_circle");
    }
}

std::unique_ptr<ShapeHandle> make_extrude_ellipse_on_frame(
    double ox, double oy, double oz,
    double nx, double ny, double nz,
    double ux, double uy, double uz,
    double vx, double vy, double vz,
    double cx, double cy,
    double rx, double ry,
    double rot_rad,
    double height,
    bool symmetric) {
    OcctScopedLock lock(g_occt_kernel_mutex, "ExtrudeEllipse");
    gp_Vec u_vec, v_vec, n_vec;
    if (!is_valid_pos(rx, 1e-3) || !is_valid_pos(ry, 1e-3) ||
        !std::isfinite(height) || std::abs(height) < 1e-4 || std::abs(height) > MAX_CAD_DIM ||
        !is_valid_coord(cx) || !is_valid_coord(cy) || !std::isfinite(rot_rad) ||
        !is_valid_coord(ox) || !is_valid_coord(oy) || !is_valid_coord(oz) ||
        !normalize_plane_frame(ux, uy, uz, vx, vy, vz, nx, ny, nz, u_vec, v_vec, n_vec)) {
        throw std::runtime_error(
            "E_INVALID_INPUT|Ellipse radii (>1e-3), height (|height|>=1e-4), center, rotation, or plane frame is invalid");
    }

    try {
        gp_Dir n_dir(n_vec);

        double shift = symmetric ? -0.5 * height : 0.0;
        gp_Pnt center(
            ox + cx * u_vec.X() + cy * v_vec.X() + shift * n_vec.X(),
            oy + cx * u_vec.Y() + cy * v_vec.Y() + shift * n_vec.Y(),
            oz + cx * u_vec.Z() + cy * v_vec.Z() + shift * n_vec.Z());

        double cos_r = std::cos(rot_rad);
        double sin_r = std::sin(rot_rad);
        gp_Vec ex = u_vec * cos_r + v_vec * sin_r;
        gp_Vec ey = u_vec * (-sin_r) + v_vec * cos_r;

        // OCCT gp_Elips strictly requires MajorRadius >= MinorRadius.
        // Swap major/minor and rotate X-direction by +90 deg when ry > rx.
        double major_r = rx;
        double minor_r = ry;
        gp_Vec x_vec = ex;
        if (ry > rx) {
            major_r = ry;
            minor_r = rx;
            x_vec = ey;
        }
        if (x_vec.Magnitude() < 1e-9 || std::abs(gp_Vec(gp_Dir(x_vec)).Dot(n_vec)) > 1.0 - 1e-6) {
            throw std::runtime_error("E_INVALID_INPUT|Ellipse plane frame axes are degenerate");
        }

        gp_Ax2 ax2(center, n_dir, gp_Dir(x_vec));
        gp_Elips elips(ax2, major_r, minor_r);
        TopoDS_Edge edge = BRepBuilderAPI_MakeEdge(elips);
        TopoDS_Wire wire = BRepBuilderAPI_MakeWire(edge);
        BRepBuilderAPI_MakeFace mk_face(wire, true);
        if (!mk_face.IsDone()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT MakeFace from ellipse failed");
        }

        gp_Vec prism_vec(n_vec.X() * height, n_vec.Y() * height, n_vec.Z() * height);
        BRepPrimAPI_MakePrism prism(mk_face.Face(), prism_vec, true);
        prism.Build();
        if (!prism.IsDone()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT MakePrism (ellipse) failed");
        }
        Handle(BRepTools_History) fix_hist;
        auto res = finalize_solid(prism.Shape(), "ExtrudeEllipse", &fix_hist);
        attach_prism_history(*res, prism, wire, fix_hist);
        return res;
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(std::string("E_OPERATION_FAILED|OCCT ExtrudeEllipse error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in make_extrude_ellipse_on_frame");
    }
}

std::unique_ptr<ShapeHandle> make_extrude_bspline_on_frame(
    double ox, double oy, double oz,
    double nx, double ny, double nz,
    double ux, double uy, double uz,
    double vx, double vy, double vz,
    rust::Slice<const double> flat_xy,
    double height,
    bool symmetric) {
    OcctScopedLock lock(g_occt_kernel_mutex, "ExtrudeBSpline");
    if (flat_xy.size() < 6 || (flat_xy.size() % 2) != 0) {
        throw std::runtime_error("E_INVALID_INPUT|Closed B-Spline requires at least 3 2D points");
    }
    gp_Vec u_vec, v_vec, n_vec;
    if (!std::isfinite(height) || std::abs(height) < 1e-4 || std::abs(height) > MAX_CAD_DIM ||
        !is_valid_coord(ox) || !is_valid_coord(oy) || !is_valid_coord(oz) ||
        !normalize_plane_frame(ux, uy, uz, vx, vy, vz, nx, ny, nz, u_vec, v_vec, n_vec)) {
        throw std::runtime_error("E_INVALID_INPUT|B-Spline extrude height (|height|>=1e-4) or plane frame is invalid");
    }
    for (size_t i = 0; i < flat_xy.size(); ++i) {
        if (!is_valid_coord(flat_xy[i])) {
            throw std::runtime_error("E_INVALID_INPUT|B-Spline contains non-finite or out-of-range coordinate");
        }
    }

    try {
        gp_Dir n_dir(n_vec);

        double shift = symmetric ? -0.5 * height : 0.0;
        gp_Pnt base_origin(
            ox + shift * n_vec.X(),
            oy + shift * n_vec.Y(),
            oz + shift * n_vec.Z());

        size_t n_raw = flat_xy.size() / 2;
        std::vector<gp_Pnt> clean_pts;
        clean_pts.reserve(n_raw);
        for (size_t i = 0; i < n_raw; ++i) {
            double x = flat_xy[2 * i];
            double y = flat_xy[2 * i + 1];
            gp_Pnt p(
                base_origin.X() + x * u_vec.X() + y * v_vec.X(),
                base_origin.Y() + x * u_vec.Y() + y * v_vec.Y(),
                base_origin.Z() + x * u_vec.Z() + y * v_vec.Z());
            if (clean_pts.empty() || clean_pts.back().Distance(p) >= 2e-5) {
                clean_pts.push_back(p);
            }
        }
        // Drop duplicated closing point because periodic GeomAPI_Interpolate closes back to point 1.
        if (clean_pts.size() >= 2 && clean_pts.front().Distance(clean_pts.back()) < 2e-5) {
            clean_pts.pop_back();
        }
        if (clean_pts.size() < 3) {
            throw std::runtime_error("E_INVALID_INPUT|Closed B-Spline requires at least 3 distinct 2D points");
        }

        Handle(Geom_BSplineCurve) curve;
        // Primary: periodic C2 interpolation through all 2D sketch control points.
        try {
            Handle(TColgp_HArray1OfPnt) pts =
                new TColgp_HArray1OfPnt(1, static_cast<int>(clean_pts.size()));
            for (size_t i = 0; i < clean_pts.size(); ++i) {
                pts->SetValue(static_cast<int>(i + 1), clean_pts[i]);
            }
            GeomAPI_Interpolate interp(pts, Standard_True, 1e-5);
            interp.Perform();
            if (interp.IsDone()) {
                curve = interp.Curve();
            }
        } catch (const Standard_Failure&) {
            curve.Nullify();
        }

        // Fallback: closed C2 B-Spline approximation via GeomAPI_PointsToBSpline.
        if (curve.IsNull()) {
            try {
                int n_closed = static_cast<int>(clean_pts.size()) + 1;
                TColgp_Array1OfPnt arr(1, n_closed);
                for (size_t i = 0; i < clean_pts.size(); ++i) {
                    arr.SetValue(static_cast<int>(i + 1), clean_pts[i]);
                }
                arr.SetValue(n_closed, clean_pts[0]);
                GeomAPI_PointsToBSpline bsp(arr, 2, 3, GeomAbs_C2, 1e-3);
                if (bsp.IsDone()) {
                    curve = bsp.Curve();
                }
            } catch (const Standard_Failure&) {
                curve.Nullify();
            }
        }

        if (curve.IsNull()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT closed B-Spline curve fit failed");
        }

        TopoDS_Edge edge = BRepBuilderAPI_MakeEdge(curve);
        BRepBuilderAPI_MakeWire mk_wire;
        mk_wire.Add(edge);
        if (!curve->IsClosed()) {
            gp_Pnt p_start = curve->Value(curve->FirstParameter());
            gp_Pnt p_end = curve->Value(curve->LastParameter());
            if (p_start.Distance(p_end) > 1e-6) {
                mk_wire.Add(BRepBuilderAPI_MakeEdge(p_end, p_start));
            }
        }
        if (!mk_wire.IsDone()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT MakeWire from B-Spline failed");
        }
        TopoDS_Wire wire = mk_wire.Wire();
        gp_Pln base_pln(base_origin, n_dir);
        if (!wire.Closed()) {
            TopoDS_Face pln_face = BRepBuilderAPI_MakeFace(base_pln);
            ShapeFix_Wire sfw(wire, pln_face, 1e-4);
            sfw.FixClosed();
            sfw.FixConnected();
            wire = sfw.Wire();
        }

        TopoDS_Face face;
        BRepBuilderAPI_MakeFace mk_face(base_pln, wire, true);
        if (mk_face.IsDone()) {
            face = mk_face.Face();
        } else {
            BRepBuilderAPI_MakeFace mk_face_fallback(wire, true);
            if (!mk_face_fallback.IsDone()) {
                throw std::runtime_error("E_OPERATION_FAILED|OCCT MakeFace from B-Spline wire failed");
            }
            face = mk_face_fallback.Face();
        }

        gp_Vec prism_vec(n_vec.X() * height, n_vec.Y() * height, n_vec.Z() * height);
        BRepPrimAPI_MakePrism prism(face, prism_vec, true);
        prism.Build();
        if (!prism.IsDone()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT MakePrism (B-Spline) failed");
        }
        Handle(BRepTools_History) fix_hist;
        auto res = finalize_solid(prism.Shape(), "ExtrudeBSpline", &fix_hist);
        attach_prism_history(*res, prism, wire, fix_hist);
        return res;
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(std::string("E_OPERATION_FAILED|OCCT ExtrudeBSpline error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in make_extrude_bspline_on_frame");
    }
}

std::unique_ptr<ShapeHandle> extrude_wire_segments(
    double ox, double oy, double oz,
    double ux, double uy, double uz,
    double vx, double vy, double vz,
    double nx, double ny, double nz,
    rust::Slice<const uint8_t> seg_types,
    rust::Slice<const double> seg_coords,
    double depth,
    bool symmetric) {
    OcctScopedLock lock(g_occt_kernel_mutex, "ExtrudeProfile");
    size_t n_seg = seg_types.size();
    if (n_seg == 0 || seg_coords.size() != n_seg * 6) {
        throw std::runtime_error("E_INVALID_INPUT|Invalid wire segment array for analytical extrusion");
    }
    gp_Vec u_vec, v_vec, n_vec;
    if (!std::isfinite(depth) || std::abs(depth) <= 1e-6 || std::abs(depth) > MAX_CAD_DIM ||
        !is_valid_coord(ox) || !is_valid_coord(oy) || !is_valid_coord(oz) ||
        !normalize_plane_frame(ux, uy, uz, vx, vy, vz, nx, ny, nz, u_vec, v_vec, n_vec)) {
        throw std::runtime_error("E_INVALID_INPUT|Extrude depth or plane frame is invalid");
    }
    for (size_t i = 0; i < seg_coords.size(); ++i) {
        if (!is_valid_coord(seg_coords[i])) {
            throw std::runtime_error("E_INVALID_INPUT|Wire segment contains non-finite coordinate");
        }
    }

    try {
        double shift = symmetric ? -0.5 * depth : 0.0;
        auto to_pnt = [&](double x, double y) -> gp_Pnt {
            return gp_Pnt(
                ox + x * u_vec.X() + y * v_vec.X() + shift * n_vec.X(),
                oy + x * u_vec.Y() + y * v_vec.Y() + shift * n_vec.Y(),
                oz + x * u_vec.Z() + y * v_vec.Z() + shift * n_vec.Z());
        };

        BRepBuilderAPI_MakeWire mk_wire;
        size_t added_edges = 0;
        for (size_t i = 0; i < n_seg; ++i) {
            double x0 = seg_coords[6 * i + 0];
            double y0 = seg_coords[6 * i + 1];
            double xm = seg_coords[6 * i + 2];
            double ym = seg_coords[6 * i + 3];
            double x1 = seg_coords[6 * i + 4];
            double y1 = seg_coords[6 * i + 5];

            gp_Pnt p0 = to_pnt(x0, y0);
            gp_Pnt p1 = to_pnt(x1, y1);

            if (seg_types[i] == 1) {
                gp_Pnt pm = to_pnt(xm, ym);
                if (p0.Distance(pm) < 1e-6 || pm.Distance(p1) < 1e-6 || p0.Distance(p1) < 1e-7) {
                    continue;
                }
                GC_MakeArcOfCircle arc(p0, pm, p1);
                if (!arc.IsDone()) {
                    throw std::runtime_error("E_OPERATION_FAILED|OCCT GC_MakeArcOfCircle failed (collinear or degenerate arc)");
                }
                TopoDS_Edge edge = BRepBuilderAPI_MakeEdge(arc.Value());
                mk_wire.Add(edge);
                added_edges++;
            } else {
                if (p0.Distance(p1) < 1e-7) {
                    continue;
                }
                TopoDS_Edge edge = BRepBuilderAPI_MakeEdge(p0, p1);
                mk_wire.Add(edge);
                added_edges++;
            }
        }

        if (added_edges == 0 || !mk_wire.IsDone()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT MakeWire (analytical segments) failed or wire is empty");
        }
        TopoDS_Wire wire = mk_wire.Wire();
        if (!wire.Closed()) {
            gp_Pnt base_origin(
                ox + shift * n_vec.X(),
                oy + shift * n_vec.Y(),
                oz + shift * n_vec.Z());
            gp_Pln base_pln(base_origin, gp_Dir(n_vec));
            TopoDS_Face pln_face = BRepBuilderAPI_MakeFace(base_pln);
            ShapeFix_Wire sfw(wire, pln_face, 1e-5);
            sfw.FixReorder();
            sfw.FixConnected(1e-5);
            sfw.FixClosed(1e-5);
            wire = sfw.Wire();
        }
        if (wire.IsNull() || !wire.Closed()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT MakeWire (analytical segments) failed or wire is not closed");
        }
        BRepBuilderAPI_MakeFace mk_face(wire, true);
        if (!mk_face.IsDone()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT MakeFace from analytical wire failed");
        }
        gp_Vec prism_vec(n_vec.X() * depth, n_vec.Y() * depth, n_vec.Z() * depth);
        BRepPrimAPI_MakePrism prism(mk_face.Face(), prism_vec, true);
        prism.Build();
        if (!prism.IsDone()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT MakePrism (analytical wire) failed");
        }
        Handle(BRepTools_History) fix_hist;
        auto res = finalize_solid(prism.Shape(), "ExtrudeWire", &fix_hist);
        attach_prism_history(*res, prism, wire, fix_hist);
        return res;
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(std::string("E_OPERATION_FAILED|OCCT ExtrudeWire error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in extrude_wire_segments");
    }
}

std::unique_ptr<ShapeHandle> revolve_polygon(
    double ox, double oy, double oz,
    double ux, double uy, double uz,
    double vx, double vy, double vz,
    rust::Slice<const double> pts_xy,
    double ax_ox, double ax_oy, double ax_oz,
    double ax_dx, double ax_dy, double ax_dz,
    double angle_deg) {
    OcctScopedLock lock(g_occt_kernel_mutex, "Revolve");
    if (pts_xy.size() < 6 || (pts_xy.size() % 2) != 0) {
        throw std::runtime_error("E_INVALID_INPUT|Revolve profile requires at least 3 2D points");
    }
    if (!std::isfinite(angle_deg) || std::abs(angle_deg) <= 1e-3 || std::abs(angle_deg) > 360.0 ||
        !is_valid_coord(ox) || !is_valid_coord(oy) || !is_valid_coord(oz) ||
        !is_valid_coord(ax_ox) || !is_valid_coord(ax_oy) || !is_valid_coord(ax_oz) ||
        !is_valid_dir(ax_dx, ax_dy, ax_dz) || !is_valid_dir(ux, uy, uz) || !is_valid_dir(vx, vy, vz)) {
        throw std::runtime_error("E_INVALID_INPUT|Revolve angle, axis, or plane frame is invalid");
    }
    for (size_t i = 0; i < pts_xy.size(); ++i) {
        if (!is_valid_coord(pts_xy[i])) {
            throw std::runtime_error("E_INVALID_INPUT|Revolve polygon contains non-finite coordinate");
        }
    }
    try {
        gp_Vec u_vec(gp_Dir(ux, uy, uz));
        gp_Vec v_vec(gp_Dir(vx, vy, vz));
        if (u_vec.Crossed(v_vec).Magnitude() < 1e-6) {
            throw std::runtime_error("E_INVALID_INPUT|Revolve plane frame U and V axes are collinear");
        }
        BRepBuilderAPI_MakePolygon poly;
        size_t n_pts = pts_xy.size() / 2;
        for (size_t i = 0; i < n_pts; ++i) {
            double x = pts_xy[2 * i];
            double y = pts_xy[2 * i + 1];
            poly.Add(gp_Pnt(
                ox + x * u_vec.X() + y * v_vec.X(),
                oy + x * u_vec.Y() + y * v_vec.Y(),
                oz + x * u_vec.Z() + y * v_vec.Z()));
        }
        poly.Close();
        if (!poly.IsDone() || poly.Wire().IsNull()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT MakePolygon for revolve failed");
        }
        BRepBuilderAPI_MakeFace mk_face(poly.Wire(), true);
        if (!mk_face.IsDone()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT MakeFace for revolve failed");
        }

        gp_Ax1 axis(gp_Pnt(ax_ox, ax_oy, ax_oz), gp_Dir(ax_dx, ax_dy, ax_dz));
        double angle_rad = angle_deg * M_PI / 180.0;
        BRepPrimAPI_MakeRevol revol(mk_face.Face(), axis, angle_rad, true);
        revol.Build();
        if (!revol.IsDone()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT MakeRevol failed");
        }
        Handle(BRepTools_History) fix_hist;
        auto res = finalize_solid(revol.Shape(), "RevolvePolygon", &fix_hist);
        attach_revolve_history(*res, revol, poly.Wire(), fix_hist);
        return res;
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(std::string("E_OPERATION_FAILED|OCCT RevolvePolygon error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in revolve_polygon");
    }
}

static void attach_prism_history(
    ShapeHandle& out,
    BRepPrimAPI_MakePrism& prism,
    const TopoDS_Shape& profile_shape,
    const Handle(BRepTools_History)& fix_hist) {
    out.face_history.clear();
    TopTools_IndexedMapOfShape out_faces;
    TopExp::MapShapes(out.shape, TopAbs_FACE, out_faces);
    if (out_faces.IsEmpty()) return;

    // Role codes: 1=CapBottom, 2=CapTop, 3=Side
    {
        std::vector<uint32_t> fids;
        collect_resolved_face_ids(prism.FirstShape(), out_faces, fix_hist, fids);
        uint32_t split_idx = 0;
        for (uint32_t fid : fids) {
            out.face_history.push_back({fid, 1, 0, split_idx++});
        }
    }
    {
        std::vector<uint32_t> fids;
        collect_resolved_face_ids(prism.LastShape(), out_faces, fix_hist, fids);
        uint32_t split_idx = 0;
        for (uint32_t fid : fids) {
            out.face_history.push_back({fid, 2, 0, split_idx++});
        }
    }
    TopTools_IndexedMapOfShape wire_edges;
    TopExp::MapShapes(profile_shape, TopAbs_EDGE, wire_edges);
    for (int ei = 1; ei <= wire_edges.Extent(); ++ei) {
        const TopTools_ListOfShape& gen = prism.Generated(wire_edges(ei));
        uint32_t split_idx = 0;
        for (TopTools_ListOfShape::Iterator it(gen); it.More(); it.Next()) {
            std::vector<uint32_t> fids;
            collect_resolved_face_ids(it.Value(), out_faces, fix_hist, fids);
            for (uint32_t fid : fids) {
                out.face_history.push_back({fid, 3, static_cast<uint32_t>(ei - 1), split_idx++});
            }
        }
    }
}

static void attach_revolve_history(
    ShapeHandle& out,
    BRepPrimAPI_MakeRevol& revol,
    const TopoDS_Wire& wire,
    const Handle(BRepTools_History)& fix_hist) {
    out.face_history.clear();
    TopTools_IndexedMapOfShape out_faces;
    TopExp::MapShapes(out.shape, TopAbs_FACE, out_faces);
    if (out_faces.IsEmpty()) return;

    // Role codes: 9=RevolveStart, 10=RevolveEnd, 11=RevolveSide
    {
        std::vector<uint32_t> fids;
        collect_resolved_face_ids(revol.FirstShape(), out_faces, fix_hist, fids);
        uint32_t split_idx = 0;
        for (uint32_t fid : fids) {
            out.face_history.push_back({fid, 9, 0, split_idx++});
        }
    }
    {
        std::vector<uint32_t> fids;
        collect_resolved_face_ids(revol.LastShape(), out_faces, fix_hist, fids);
        uint32_t split_idx = 0;
        for (uint32_t fid : fids) {
            out.face_history.push_back({fid, 10, 0, split_idx++});
        }
    }
    TopTools_IndexedMapOfShape wire_edges;
    TopExp::MapShapes(wire, TopAbs_EDGE, wire_edges);
    for (int ei = 1; ei <= wire_edges.Extent(); ++ei) {
        const TopTools_ListOfShape& gen = revol.Generated(wire_edges(ei));
        uint32_t split_idx = 0;
        for (TopTools_ListOfShape::Iterator it(gen); it.More(); it.Next()) {
            std::vector<uint32_t> fids;
            collect_resolved_face_ids(it.Value(), out_faces, fix_hist, fids);
            for (uint32_t fid : fids) {
                out.face_history.push_back({fid, 11, static_cast<uint32_t>(ei - 1), split_idx++});
            }
        }
    }
}

static void attach_brep_tools_history(
    ShapeHandle& out,
    const TopoDS_Shape& in_a,
    const TopoDS_Shape& in_b,
    const Handle(BRepTools_History)& hist) {
    out.face_history.clear();
    out.deleted_a_faces.clear();
    out.deleted_b_faces.clear();
    if (hist.IsNull() || out.shape.IsNull()) return;

    TopTools_IndexedMapOfShape out_faces;
    TopExp::MapShapes(out.shape, TopAbs_FACE, out_faces);
    if (out_faces.IsEmpty()) return;

    auto trace_input = [&](const TopoDS_Shape& src, uint8_t role_code, std::vector<uint32_t>& del_vec) {
        if (src.IsNull()) return;
        TopTools_IndexedMapOfShape src_faces;
        TopExp::MapShapes(src, TopAbs_FACE, src_faces);
        for (int i = 1; i <= src_faces.Extent(); ++i) {
            const TopoDS_Shape& f = src_faces(i);
            const uint32_t src_id = static_cast<uint32_t>(i);
            if (hist->IsRemoved(f)) {
                del_vec.push_back(src_id);
                continue;
            }
            const TopTools_ListOfShape& mods = hist->Modified(f);
            bool mapped = false;
            if (!mods.IsEmpty()) {
                uint32_t split_idx = 0;
                for (TopTools_ListOfShape::Iterator it(mods); it.More(); it.Next()) {
                    int oid = out_faces.FindIndex(it.Value());
                    if (oid >= 1) {
                        out.face_history.push_back({static_cast<uint32_t>(oid), role_code, src_id, split_idx++});
                        mapped = true;
                    }
                }
            } else {
                // Unmodified surviving face present verbatim in output
                int oid = out_faces.FindIndex(f);
                if (oid >= 1) {
                    out.face_history.push_back({static_cast<uint32_t>(oid), role_code, src_id, 0});
                    mapped = true;
                } else {
                    const TopTools_ListOfShape& gens = hist->Generated(f);
                    uint32_t split_idx = 0;
                    for (TopTools_ListOfShape::Iterator it(gens); it.More(); it.Next()) {
                        int gid = out_faces.FindIndex(it.Value());
                        if (gid >= 1) {
                            out.face_history.push_back({static_cast<uint32_t>(gid), role_code, src_id, split_idx++});
                            mapped = true;
                        }
                    }
                }
            }
            if (!mapped) {
                del_vec.push_back(src_id);
            }
        }
    };
    trace_input(in_a, 7, out.deleted_a_faces);
    trace_input(in_b, 8, out.deleted_b_faces);
}

static void remap_shifted_face_history(
    ShapeHandle& res,
    uint32_t target_face_id,
    const TopoDS_Face& orig_face) {
    if (res.shape.IsNull() || orig_face.IsNull() || target_face_id == 0) {
        return;
    }
    // If target_face_id already survived as FromInputA (role 7), leave existing mapping intact.
    for (const auto& h : res.face_history) {
        if (h.role == 7 && h.source_id == target_face_id) {
            return;
        }
    }
    BRepAdaptor_Surface orig_surf(orig_face, Standard_True);
    const GeomAbs_SurfaceType orig_type = orig_surf.GetType();
    gp_Dir orig_dir(0.0, 0.0, 1.0);
    gp_Pnt orig_loc(0.0, 0.0, 0.0);
    if (orig_type == GeomAbs_Plane) {
        orig_dir = planar_face_outward_normal(orig_face, orig_surf);
    } else if (orig_type == GeomAbs_Cylinder) {
        gp_Cylinder cyl = orig_surf.Cylinder();
        orig_dir = cyl.Axis().Direction();
        orig_loc = cyl.Location();
    } else {
        return;
    }

    TopTools_IndexedMapOfShape out_faces;
    TopExp::MapShapes(res.shape, TopAbs_FACE, out_faces);
    uint32_t remapped_splits = 0;
    for (auto& h : res.face_history) {
        if (h.role != 8 || h.out_face_id < 1 || h.out_face_id > static_cast<uint32_t>(out_faces.Extent())) {
            continue;
        }
        const TopoDS_Face& cand = TopoDS::Face(out_faces(static_cast<int>(h.out_face_id)));
        BRepAdaptor_Surface csurf(cand, Standard_True);
        if (csurf.GetType() != orig_type) {
            continue;
        }
        bool matched = false;
        if (orig_type == GeomAbs_Plane) {
            gp_Dir cn = planar_face_outward_normal(cand, csurf);
            matched = (cn.Dot(orig_dir) > 0.99);
        } else if (orig_type == GeomAbs_Cylinder) {
            gp_Cylinder ccyl = csurf.Cylinder();
            gp_Dir cax = ccyl.Axis().Direction();
            if (std::abs(cax.Dot(orig_dir)) > 0.99) {
                gp_Vec rel(orig_loc, ccyl.Location());
                gp_Vec ax_v(orig_dir);
                gp_Vec perp = rel - ax_v * rel.Dot(ax_v);
                matched = (perp.Magnitude() <= 1e-2);
            }
        }
        if (matched) {
            h.role = 7;
            h.source_id = target_face_id;
            h.split_index = remapped_splits++;
        }
    }
    if (remapped_splits > 0) {
        res.deleted_a_faces.erase(
            std::remove(res.deleted_a_faces.begin(), res.deleted_a_faces.end(), target_face_id),
            res.deleted_a_faces.end());
    }
}

template <typename MakeOp>
static void attach_fillet_chamfer_history(
    ShapeHandle& res,
    const TopoDS_Shape& in_shape,
    MakeOp& mk,
    const TopTools_IndexedMapOfShape& edge_map,
    uint8_t gen_role,
    const Handle(BRepTools_History)& fix_hist) {
    TopTools_IndexedMapOfShape in_faces, out_faces, vert_map;
    TopExp::MapShapes(in_shape, TopAbs_FACE, in_faces);
    TopExp::MapShapes(res.shape, TopAbs_FACE, out_faces);
    TopExp::MapShapes(in_shape, TopAbs_VERTEX, vert_map);
    std::vector<bool> recorded(static_cast<size_t>(out_faces.Extent()) + 1, false);

    for (int fi = 1; fi <= in_faces.Extent(); ++fi) {
        const TopoDS_Shape& f = in_faces(fi);
        if (mk.IsDeleted(f)) {
            res.deleted_a_faces.push_back(static_cast<uint32_t>(fi));
            continue;
        }
        uint32_t split_idx = 0;
        const TopTools_ListOfShape& mods = mk.Modified(f);
        if (!mods.IsEmpty()) {
            for (TopTools_ListOfShape::Iterator it(mods); it.More(); it.Next()) {
                std::vector<uint32_t> fids;
                collect_resolved_face_ids(it.Value(), out_faces, fix_hist, fids);
                for (uint32_t oid : fids) {
                    if (oid >= 1 && oid < recorded.size() && !recorded[oid]) {
                        recorded[oid] = true;
                        res.face_history.push_back({oid, 7, static_cast<uint32_t>(fi), split_idx++});
                    }
                }
            }
        } else {
            std::vector<uint32_t> fids;
            collect_resolved_face_ids(f, out_faces, fix_hist, fids);
            for (uint32_t oid : fids) {
                if (oid >= 1 && oid < recorded.size() && !recorded[oid]) {
                    recorded[oid] = true;
                    res.face_history.push_back({oid, 7, static_cast<uint32_t>(fi), split_idx++});
                }
            }
        }
        if (split_idx == 0) {
            res.deleted_a_faces.push_back(static_cast<uint32_t>(fi));
        }
    }
    for (int ei = 1; ei <= edge_map.Extent(); ++ei) {
        const TopTools_ListOfShape& gens = mk.Generated(edge_map(ei));
        uint32_t split_idx = 0;
        for (TopTools_ListOfShape::Iterator it(gens); it.More(); it.Next()) {
            std::vector<uint32_t> fids;
            collect_resolved_face_ids(it.Value(), out_faces, fix_hist, fids);
            for (uint32_t oid : fids) {
                if (oid >= 1 && oid < recorded.size() && !recorded[oid]) {
                    recorded[oid] = true;
                    res.face_history.push_back({oid, gen_role, static_cast<uint32_t>(ei), split_idx++});
                }
            }
        }
    }
    // Capture 3+-edge vertex corner blends/chamfer patches generated from vertices.
    const uint32_t edge_base = static_cast<uint32_t>(edge_map.Extent());
    for (int vi = 1; vi <= vert_map.Extent(); ++vi) {
        const TopTools_ListOfShape& gens = mk.Generated(vert_map(vi));
        uint32_t split_idx = 0;
        for (TopTools_ListOfShape::Iterator it(gens); it.More(); it.Next()) {
            std::vector<uint32_t> fids;
            collect_resolved_face_ids(it.Value(), out_faces, fix_hist, fids);
            for (uint32_t oid : fids) {
                if (oid >= 1 && oid < recorded.size() && !recorded[oid]) {
                    recorded[oid] = true;
                    res.face_history.push_back(
                        {oid, gen_role, edge_base + static_cast<uint32_t>(vi), split_idx++});
                }
            }
        }
    }
}

enum class BooleanOpKindCpp {
    Unspecified = 0,
    Fuse = 1,
    Cut = 2,
    Common = 3,
};

template <typename Op>
static bool run_single_boolean_nondestructive(
    const TopoDS_Shape& lhs,
    const TopoDS_Shape& rhs,
    double fuzzy_value,
    TopoDS_Shape& out_shape);

static double shape_volume(const TopoDS_Shape& s);

static bool shapes_have_genuine_3d_overlap(
    const TopoDS_Shape& a,
    const TopoDS_Shape& b,
    double min_overlap_vol_mm3,
    double fuzzy_mm) {
    if (a.IsNull() || b.IsNull()) {
        return false;
    }
    Bnd_Box ba, bb;
    BRepBndLib::Add(a, ba, Standard_False);
    BRepBndLib::Add(b, bb, Standard_False);
    if (ba.IsVoid() || bb.IsVoid() || ba.IsOut(bb)) {
        return false;
    }
    double ax0 = 0.0, ay0 = 0.0, az0 = 0.0, ax1 = 0.0, ay1 = 0.0, az1 = 0.0;
    double bx0 = 0.0, by0 = 0.0, bz0 = 0.0, bx1 = 0.0, by1 = 0.0, bz1 = 0.0;
    ba.Get(ax0, ay0, az0, ax1, ay1, az1);
    bb.Get(bx0, by0, bz0, bx1, by1, bz1);
    const double ox = std::min(ax1, bx1) - std::max(ax0, bx0);
    const double oy = std::min(ay1, by1) - std::max(ay0, by0);
    const double oz = std::min(az1, bz1) - std::max(az0, bz0);
    if (ox <= 1e-9 || oy <= 1e-9 || oz <= 1e-9) {
        return false;
    }

    auto is_strictly_inside = [](const TopoDS_Shape& s, const gp_Pnt& p) -> bool {
        try {
            BRepClass3d_SolidClassifier cls(s, p, 1e-6);
            return cls.State() == TopAbs_IN;
        } catch (const Standard_Failure&) {
            return false;
        }
    };

    // Fast strict-interior probes: volume centroid + inward face probes of `b` against `a`.
    try {
        GProp_GProps bp;
        BRepGProp::VolumeProperties(b, bp);
        gp_Pnt bc = bp.CentreOfMass();
        if (is_strictly_inside(b, bc) && is_strictly_inside(a, bc)) {
            return true;
        }
        const double step = std::clamp(std::min({ox, oy, oz}) * 0.1, 1e-4, 0.25);
        int probed = 0;
        for (TopExp_Explorer exp(b, TopAbs_FACE); exp.More() && probed < 12; exp.Next()) {
            const TopoDS_Face& f = TopoDS::Face(exp.Current());
            BRepAdaptor_Surface surf(f, Standard_True);
            if (surf.GetType() == GeomAbs_Plane) {
                GProp_GProps fp;
                BRepGProp::SurfaceProperties(f, fp);
                gp_Dir n = planar_face_outward_normal(f, surf);
                gp_Pnt pin = fp.CentreOfMass().Translated(gp_Vec(n) * (-step));
                if (is_strictly_inside(b, pin) && is_strictly_inside(a, pin)) {
                    return true;
                }
                probed++;
            }
        }
    } catch (const Standard_Failure&) {
    }

    // Fallback exact Common check when probes miss a narrow overlap crescent.
    try {
        TopoDS_Shape common_shape;
        const double probe_fuzzy = std::clamp(fuzzy_mm, 1e-7, 1e-5);
        if (run_single_boolean_nondestructive<BRepAlgoAPI_Common>(a, b, probe_fuzzy, common_shape)) {
            const double vc = std::abs(shape_volume(common_shape));
            if (std::isfinite(vc) && vc > min_overlap_vol_mm3) {
                return true;
            }
        }
    } catch (const Standard_Failure&) {
    }
    return false;
}

static TopoDS_Shape unify_same_domain_guarded(
    const TopoDS_Shape& shape,
    double known_v_old = -1.0,
    Handle(BRepTools_History)* out_unify_hist = nullptr,
    const ShapeFixBudgetCpp* explicit_budget = nullptr) {
    if (shape.IsNull()) {
        return shape;
    }
    try {
        const ShapeFixBudgetCpp budget = (explicit_budget != nullptr)
            ? *explicit_budget
            : compute_shape_fix_budget_for_shape(shape);
        const double v_hint = (std::isfinite(known_v_old) && known_v_old > 0.0)
            ? known_v_old
            : std::abs(shape_volume(shape));
        const double min_solid_floor = std::min(1e-6, std::max(1e-12, v_hint * 1e-4));
        const ShapePreservationSnapshotCpp before_snap =
            capture_preservation_snapshot(shape, min_solid_floor);
        if (before_snap.solid_count == 0 || !before_snap.all_solids_positive ||
            !std::isfinite(before_snap.volume_mm3) || before_snap.volume_mm3 <= min_solid_floor) {
            return shape;
        }

        ShapeUpgrade_UnifySameDomain unify(shape, Standard_True, Standard_True, Standard_False);
        unify.SetSafeInputMode(Standard_True);
        unify.SetLinearTolerance(std::min(budget.precision_mm, 1e-6));
        unify.Build();
        const TopoDS_Shape& res = unify.Shape();
        if (res.IsNull()) {
            return shape;
        }
        BRepCheck_Analyzer analyzer(res);
        if (!analyzer.IsValid()) {
            return shape;
        }
        const ShapePreservationSnapshotCpp after_snap =
            capture_preservation_snapshot(res, min_solid_floor);
        if (check_shape_preservation(before_snap, after_snap, budget.max_tol_mm, false)) {
            if (out_unify_hist != nullptr) {
                *out_unify_hist = unify.History();
            }
            return res;
        }
        return shape;
    } catch (const Standard_Failure&) {
        return shape;
    } catch (...) {
        return shape;
    }
}

static std::unique_ptr<ShapeHandle> finalize_boolean_result(
    const TopoDS_Shape& raw_shape,
    const char* op_name,
    const TopoDS_Shape* src_a = nullptr,
    const TopoDS_Shape* src_b = nullptr,
    const Handle(BRepTools_History)& op_hist = Handle(BRepTools_History)(),
    const TopTools_ListOfShape* src_b_list = nullptr,
    BooleanOpKindCpp op_kind = BooleanOpKindCpp::Unspecified,
    double fuzzy_used_mm = 1e-7) {
    Handle(BRepTools_History) fix_hist;
    std::unique_ptr<ShapeHandle> finalized = finalize_solid(raw_shape, op_name, &fix_hist);

    // Scale-aware sliver volume floor: 1e-5 mm^3 for standard/macro parts, tightened proportionally
    // for valid micro-components (< 10 mm^3) while still rejecting negative or degenerate slivers.
    double min_solid_vol_mm3 = 1e-5;
    double va = 0.0;
    int a_solids = 0;
    if (src_a != nullptr && !src_a->IsNull()) {
        for (TopExp_Explorer exp(*src_a, TopAbs_SOLID); exp.More(); exp.Next()) {
            a_solids++;
            GProp_GProps sp;
            BRepGProp::VolumeProperties(exp.Current(), sp);
            if (std::isfinite(sp.Mass())) {
                va += std::abs(sp.Mass());
            }
        }
        if (std::isfinite(va) && va > 0.0 && va < 10.0) {
            min_solid_vol_mm3 = std::max(1e-12, std::min(1e-5, va * 1e-4));
        }
    }

    // Validate every TopAbs_SOLID individually: reject negatively-oriented (sv <= 0) or
    // degenerate sliver solids (< min_solid_vol_mm3) and compute exact pre-unify total volume.
    double pre_total_vol = 0.0;
    int pre_solids = 0;
    for (TopExp_Explorer exp(finalized->shape, TopAbs_SOLID); exp.More(); exp.Next()) {
        GProp_GProps sprops;
        BRepGProp::VolumeProperties(exp.Current(), sprops);
        const double sv = sprops.Mass();
        if (!std::isfinite(sv) || sv < min_solid_vol_mm3) {
            throw std::runtime_error(
                std::string("E_ZERO_VOLUME|") + op_name +
                ": Ergebnis enthaelt einen negativ orientierten oder degenerierten Sliver (< 1e-5 mm^3)");
        }
        pre_total_vol += sv;
        pre_solids++;
    }
    if (pre_solids == 0 || !std::isfinite(pre_total_vol) || pre_total_vol < min_solid_vol_mm3) {
        throw std::runtime_error(
            std::string("E_ZERO_VOLUME|") + op_name + ": Ergebnis ist ein degenerierter Sliver (< 1e-5 mm^3)");
    }

    Handle(BRepTools_History) combined_hist;
    if (!op_hist.IsNull()) {
        combined_hist = new BRepTools_History();
        combined_hist->Merge(op_hist);
        if (!fix_hist.IsNull()) {
            combined_hist->Merge(fix_hist);
        }
    }

    double final_total_vol = pre_total_vol;
    int final_solids = pre_solids;

    Handle(BRepTools_History) unify_hist;
    TopoDS_Shape unified = unify_same_domain_guarded(finalized->shape, pre_total_vol, &unify_hist);
    if (!unified.IsNull() && !unified.IsSame(finalized->shape)) {
        double post_total_vol = 0.0;
        int post_solids = 0;
        for (TopExp_Explorer exp(unified, TopAbs_SOLID); exp.More(); exp.Next()) {
            GProp_GProps sprops;
            BRepGProp::VolumeProperties(exp.Current(), sprops);
            const double sv = sprops.Mass();
            if (!std::isfinite(sv) || sv < min_solid_vol_mm3) {
                throw std::runtime_error(
                    std::string("E_ZERO_VOLUME|") + op_name +
                    ": Ergebnis enthaelt einen negativ orientierten oder degenerierten Sliver (< 1e-5 mm^3)");
            }
            post_total_vol += sv;
            post_solids++;
        }
        if (post_solids == 0 || !std::isfinite(post_total_vol) || post_total_vol < min_solid_vol_mm3) {
            throw std::runtime_error(
                std::string("E_ZERO_VOLUME|") + op_name + ": Ergebnis ist ein degenerierter Sliver (< 1e-5 mm^3)");
        }
        finalized->shape = unified;
        final_total_vol = post_total_vol;
        final_solids = post_solids;
        if (!combined_hist.IsNull() && !unify_hist.IsNull()) {
            combined_hist->Merge(unify_hist);
        }
    }

    // Semantic Boolean invariants: catch silent no-op Cuts, un-fused overlapping Fuses,
    // and impossible volume bounds BEFORE accepting a recovery stage.
    if (op_kind != BooleanOpKindCpp::Unspecified && src_a != nullptr && va > 0.0) {
        double vb_sum = 0.0;
        double vb_max = 0.0;
        int b_solids = 0;
        auto accum_b = [&](const TopoDS_Shape& bs) {
            if (bs.IsNull()) return;
            double v_item = 0.0;
            for (TopExp_Explorer exp(bs, TopAbs_SOLID); exp.More(); exp.Next()) {
                b_solids++;
                GProp_GProps sp;
                BRepGProp::VolumeProperties(exp.Current(), sp);
                if (std::isfinite(sp.Mass())) {
                    v_item += std::abs(sp.Mass());
                }
            }
            vb_sum += v_item;
            vb_max = std::max(vb_max, v_item);
        };
        if (src_b != nullptr) {
            accum_b(*src_b);
        } else if (src_b_list != nullptr) {
            for (TopTools_ListOfShape::Iterator it(*src_b_list); it.More(); it.Next()) {
                accum_b(it.Value());
            }
        }

        if (vb_sum > 0.0) {
            const double upper_tol = std::max(1e-5, 5e-4 * std::max(va, vb_sum));
            if (op_kind == BooleanOpKindCpp::Cut) {
                if (final_total_vol > va + upper_tol) {
                    throw std::runtime_error(
                        std::string("E_BOOLEAN_FAILED|") + op_name +
                        ": Cut vergroesserte Volumen ueber Ausgangskoerper hinaus");
                }
                if (final_total_vol < va - vb_sum - upper_tol) {
                    throw std::runtime_error(
                        std::string("E_BOOLEAN_FAILED|") + op_name +
                        ": Cut entfernte mehr Volumen als Werkzeugvolumen");
                }
                // Check for silent no-op Cut when genuine 3D overlap exists (only triggered
                // when |V_res - V_a| is negligible -> zero cost on all normal cuts!).
                const double noop_tol = std::max(1e-7, std::min(1e-5 * va, 1e-3 * vb_sum));
                if (final_total_vol >= va - noop_tol) {
                    const double min_ov = std::max(1e-5, 1e-5 * std::min(va, vb_sum));
                    bool has_overlap = false;
                    if (src_b != nullptr) {
                        has_overlap = shapes_have_genuine_3d_overlap(*src_a, *src_b, min_ov, fuzzy_used_mm);
                    } else if (src_b_list != nullptr) {
                        for (TopTools_ListOfShape::Iterator it(*src_b_list); it.More(); it.Next()) {
                            if (shapes_have_genuine_3d_overlap(*src_a, it.Value(), min_ov, fuzzy_used_mm)) {
                                has_overlap = true;
                                break;
                            }
                        }
                    }
                    if (has_overlap) {
                        throw std::runtime_error(
                            std::string("E_BOOLEAN_FAILED|") + op_name +
                            ": Cut gab trotz realer 3D-Ueberlappung unveraendertes Ausgangsvolumen zurueck");
                    }
                }
            } else if (op_kind == BooleanOpKindCpp::Fuse) {
                if (final_total_vol < std::max(va, vb_max) - upper_tol) {
                    throw std::runtime_error(
                        std::string("E_BOOLEAN_FAILED|") + op_name +
                        ": Fuse unterschritt das groesste Ausgangsvolumen");
                }
                if (final_total_vol > va + vb_sum + upper_tol) {
                    throw std::runtime_error(
                        std::string("E_BOOLEAN_FAILED|") + op_name +
                        ": Fuse ueberschritt die Summe der Ausgangsvolumina");
                }
                // Binary Fuse of two single solids that have genuine 3D volume overlap MUST
                // merge into a single solid (cannot silently return 2 un-fused overlapping solids).
                if (src_b != nullptr && a_solids == 1 && b_solids == 1 && final_solids >= 2) {
                    const double min_ov = std::max(1e-5, 1e-5 * std::min(va, vb_sum));
                    if (shapes_have_genuine_3d_overlap(*src_a, *src_b, min_ov, fuzzy_used_mm)) {
                        throw std::runtime_error(
                            std::string("E_BOOLEAN_FAILED|") + op_name +
                            ": Fuse liess ueberlappende Volumenkoerper unverschmolzen getrennt");
                    }
                }
            } else if (op_kind == BooleanOpKindCpp::Common) {
                if (final_total_vol > std::min(va, vb_sum) + upper_tol) {
                    throw std::runtime_error(
                        std::string("E_BOOLEAN_FAILED|") + op_name +
                        ": Common ueberschritt min(Va, Vb)");
                }
            }
        }
    }

    if (!combined_hist.IsNull() && src_a != nullptr) {
        TopoDS_Shape combined_b;
        if (src_b != nullptr) {
            combined_b = *src_b;
        } else if (src_b_list != nullptr && !src_b_list->IsEmpty()) {
            TopoDS_Compound comp_b;
            BRep_Builder bb;
            bb.MakeCompound(comp_b);
            for (TopTools_ListOfShape::Iterator it(*src_b_list); it.More(); it.Next()) {
                if (!it.Value().IsNull()) {
                    bb.Add(comp_b, it.Value());
                }
            }
            combined_b = comp_b;
        }
        attach_brep_tools_history(*finalized, *src_a, combined_b, combined_hist);
    }
    return finalized;
}

static inline uint32_t safe_map_extent(const TopTools_IndexedMapOfShape& map) {
    return static_cast<uint32_t>(std::max(0, map.Extent()));
}

static inline bool valid_map_id(uint32_t id, const TopTools_IndexedMapOfShape& map) {
    const uint32_t ext = safe_map_extent(map);
    return id >= 1 && id <= ext;
}

template <typename Op>
static bool run_single_boolean_nondestructive(
    const TopoDS_Shape& lhs,
    const TopoDS_Shape& rhs,
    double fuzzy_value,
    TopoDS_Shape& out_shape) {
    TopTools_ListOfShape args;
    args.Append(lhs);
    TopTools_ListOfShape tools;
    tools.Append(rhs);

    Op op;
    op.SetArguments(args);
    op.SetTools(tools);
    op.SetNonDestructive(Standard_True);
    op.SetRunParallel(Standard_True);
    if (fuzzy_value > 0.0) {
        op.SetFuzzyValue(fuzzy_value);
    }
    op.Build();
    if (!op.IsDone() || op.HasErrors() || op.Shape().IsNull()) {
        return false;
    }
    out_shape = op.Shape();
    return true;
}

struct FaceMatchGeomCpp {
    gp_Pnt centroid;
    double area = 0.0;
    GeomAbs_SurfaceType stype = GeomAbs_OtherSurface;
    gp_Vec normal = gp_Vec(0.0, 0.0, 0.0);
    bool has_normal = false;
    double mean_curvature = 0.0;
    bool has_curvature = false;
    // Boundary topology & geometry invariants (distinguishes equal-area square vs circle,
    // different inner hole counts/locations, and rotated contours).
    uint32_t wire_count = 0;
    double perimeter_mm = 0.0;
    double isoperimetric_ratio = 0.0; // 4 * pi * A / P^2 (disk = 1.0, square = 0.7854)
    uint32_t curve_hist[4] = {0, 0, 0, 0}; // [0]=Line, [1]=Circle, [2]=Conic, [3]=Spline/Other
    std::vector<gp_Pnt> boundary_samples;
    bool valid = false;
};

static bool check_healing_geom_prerequisites_cpp(
    bool is_planar,
    bool has_normal_a,
    bool has_normal_b,
    bool has_curv_a,
    bool has_curv_b) {
    // Missing surface normals on EITHER face must NEVER silently bypass the normal check.
    if (!has_normal_a || !has_normal_b) {
        return false;
    }
    // Non-planar surfaces require verified finite curvature on BOTH faces.
    if (!is_planar && (!has_curv_a || !has_curv_b)) {
        return false;
    }
    return true;
}

static double bidirectional_boundary_hausdorff_mm(
    const std::vector<gp_Pnt>& a,
    const std::vector<gp_Pnt>& b) {
    if (a.empty() || b.empty()) {
        return std::numeric_limits<double>::infinity();
    }
    auto directed = [](const std::vector<gp_Pnt>& src, const std::vector<gp_Pnt>& dst) -> double {
        double max_d = 0.0;
        for (const auto& p : src) {
            double best = std::numeric_limits<double>::infinity();
            for (const auto& q : dst) {
                double d = p.Distance(q);
                if (d < best) {
                    best = d;
                }
            }
            if (!std::isfinite(best)) {
                return std::numeric_limits<double>::infinity();
            }
            if (best > max_d) {
                max_d = best;
            }
        }
        return max_d;
    };
    return std::max(directed(a, b), directed(b, a));
}

static FaceMatchGeomCpp extract_face_match_geom(const TopoDS_Face& face) {
    FaceMatchGeomCpp g;
    try {
        GProp_GProps gp;
        BRepGProp::SurfaceProperties(face, gp);
        g.centroid = gp.CentreOfMass();
        g.area = std::abs(gp.Mass());
        if (!std::isfinite(g.area) || g.area <= 1e-12 ||
            !std::isfinite(g.centroid.X()) ||
            !std::isfinite(g.centroid.Y()) ||
            !std::isfinite(g.centroid.Z())) {
            return g;
        }
        BRepAdaptor_Surface surf(face, Standard_False);
        g.stype = surf.GetType();
        double umin = 0.0, umax = 0.0, vmin = 0.0, vmax = 0.0;
        BRepTools::UVBounds(face, umin, umax, vmin, vmax);
        if (std::isfinite(umin) && std::isfinite(umax) &&
            std::isfinite(vmin) && std::isfinite(vmax)) {
            const double um = 0.5 * (umin + umax);
            const double vm = 0.5 * (vmin + vmax);
            if (g.stype == GeomAbs_Plane) {
                gp_Dir d = planar_face_outward_normal(face, surf);
                g.normal = gp_Vec(d.X(), d.Y(), d.Z());
                g.has_normal = true;
                g.mean_curvature = 0.0;
                g.has_curvature = true;
            } else {
                BRepLProp_SLProps props(surf, um, vm, 2, 1e-6);
                if (props.IsNormalDefined()) {
                    gp_Dir nd = props.Normal();
                    if (face.Orientation() == TopAbs_REVERSED) {
                        nd.Reverse();
                    }
                    g.normal = gp_Vec(nd.X(), nd.Y(), nd.Z());
                    g.has_normal = true;
                }
                if (props.IsCurvatureDefined()) {
                    double hm = props.MeanCurvature();
                    if (face.Orientation() == TopAbs_REVERSED) {
                        hm = -hm;
                    }
                    if (std::isfinite(hm)) {
                        g.mean_curvature = hm;
                        g.has_curvature = true;
                    }
                }
            }
        }

        // Extract boundary topology & sampled boundary contour points.
        TopTools_IndexedMapOfShape wires, edges;
        TopExp::MapShapes(face, TopAbs_WIRE, wires);
        TopExp::MapShapes(face, TopAbs_EDGE, edges);
        g.wire_count = safe_map_extent(wires);

        double perim = 0.0;
        constexpr size_t MAX_SAMPLES = 48;
        int non_degen_edges = 0;
        for (int ei = 1; ei <= edges.Extent(); ++ei) {
            if (!BRep_Tool::Degenerated(TopoDS::Edge(edges(ei)))) {
                non_degen_edges += 1;
            }
        }
        const int samples_per_edge =
            (non_degen_edges > 0)
                ? std::clamp(static_cast<int>(MAX_SAMPLES) / non_degen_edges, 2, 12)
                : 0;
        g.boundary_samples.reserve(static_cast<size_t>(std::max(1, non_degen_edges * samples_per_edge)));

        for (int ei = 1; ei <= edges.Extent(); ++ei) {
            const TopoDS_Edge& e = TopoDS::Edge(edges(ei));
            if (BRep_Tool::Degenerated(e)) {
                continue;
            }
            GProp_GProps ep;
            BRepGProp::LinearProperties(e, ep);
            const double elen = std::abs(ep.Mass());
            if (std::isfinite(elen) && elen > 0.0) {
                perim += elen;
            }
            BRepAdaptor_Curve ac(e);
            switch (ac.GetType()) {
                case GeomAbs_Line:
                    g.curve_hist[0] += 1;
                    break;
                case GeomAbs_Circle:
                    g.curve_hist[1] += 1;
                    break;
                case GeomAbs_Ellipse:
                case GeomAbs_Hyperbola:
                case GeomAbs_Parabola:
                    g.curve_hist[2] += 1;
                    break;
                default:
                    g.curve_hist[3] += 1;
                    break;
            }
            const double fpar = ac.FirstParameter();
            const double lpar = ac.LastParameter();
            if (std::isfinite(fpar) && std::isfinite(lpar) && lpar > fpar) {
                for (int s = 0; s < samples_per_edge; ++s) {
                    const double t = fpar + (static_cast<double>(s) + 0.5) /
                                                static_cast<double>(samples_per_edge) * (lpar - fpar);
                    gp_Pnt sp = ac.Value(t);
                    if (std::isfinite(sp.X()) && std::isfinite(sp.Y()) && std::isfinite(sp.Z())) {
                        g.boundary_samples.push_back(sp);
                    }
                }
            }
        }
        if (!std::isfinite(perim) || perim <= 1e-9 || g.boundary_samples.empty()) {
            return g;
        }
        g.perimeter_mm = perim;
        g.isoperimetric_ratio = (4.0 * 3.14159265358979323846 * g.area) / (perim * perim);
        g.valid = true;
    } catch (const Standard_Failure&) {
        g.valid = false;
    } catch (...) {
        g.valid = false;
    }
    return g;
}

struct StrictFaceMatchResultCpp {
    // matched_cur_index[k] = 1-based index into cur_geoms (or 0 if unmatched/ambiguous)
    std::vector<int> matched_cur_index;
    std::vector<bool> is_ambiguous;
    uint32_t matched_count = 0;
    uint32_t ambiguous_count = 0;
    uint32_t unmatched_count = 0;
};

// Exact rectangular Kuhn-Munkres (Hungarian) minimum-cost assignment for `n_rows <= n_cols`.
// `cost[r * n_cols + c]` must be finite and non-negative.
// Returns `{total_min_cost, col_for_row}` where `col_for_row[r]` is 0-based column assigned to row `r`.
static std::pair<double, std::vector<int>> solve_hungarian_rect(
    int n_rows,
    int n_cols,
    const std::vector<double>& cost) {
    constexpr double INF = 1e30;
    std::vector<double> u(static_cast<size_t>(n_rows) + 1, 0.0);
    std::vector<double> v(static_cast<size_t>(n_cols) + 1, 0.0);
    std::vector<int> p(static_cast<size_t>(n_cols) + 1, 0);
    std::vector<int> way(static_cast<size_t>(n_cols) + 1, 0);

    for (int i = 1; i <= n_rows; ++i) {
        p[0] = i;
        int j0 = 0;
        std::vector<double> minv(static_cast<size_t>(n_cols) + 1, INF);
        std::vector<bool> used(static_cast<size_t>(n_cols) + 1, false);
        do {
            used[static_cast<size_t>(j0)] = true;
            const int i0 = p[static_cast<size_t>(j0)];
            double delta = INF;
            int j1 = 0;
            for (int j = 1; j <= n_cols; ++j) {
                if (!used[static_cast<size_t>(j)]) {
                    const double cur =
                        cost[static_cast<size_t>(i0 - 1) * static_cast<size_t>(n_cols) +
                             static_cast<size_t>(j - 1)] -
                        u[static_cast<size_t>(i0)] - v[static_cast<size_t>(j)];
                    if (cur < minv[static_cast<size_t>(j)]) {
                        minv[static_cast<size_t>(j)] = cur;
                        way[static_cast<size_t>(j)] = j0;
                    }
                    if (minv[static_cast<size_t>(j)] < delta) {
                        delta = minv[static_cast<size_t>(j)];
                        j1 = j;
                    }
                }
            }
            for (int j = 0; j <= n_cols; ++j) {
                if (used[static_cast<size_t>(j)]) {
                    u[static_cast<size_t>(p[static_cast<size_t>(j)])] += delta;
                    v[static_cast<size_t>(j)] -= delta;
                } else {
                    minv[static_cast<size_t>(j)] -= delta;
                }
            }
            j0 = j1;
        } while (p[static_cast<size_t>(j0)] != 0);

        do {
            const int j1 = way[static_cast<size_t>(j0)];
            p[static_cast<size_t>(j0)] = p[static_cast<size_t>(j1)];
            j0 = j1;
        } while (j0 != 0);
    }

    std::vector<int> col_for_row(static_cast<size_t>(n_rows), -1);
    for (int j = 1; j <= n_cols; ++j) {
        if (p[static_cast<size_t>(j)] > 0) {
            col_for_row[static_cast<size_t>(p[static_cast<size_t>(j)] - 1)] = j - 1;
        }
    }
    double total = 0.0;
    for (int r = 0; r < n_rows; ++r) {
        const int c = col_for_row[static_cast<size_t>(r)];
        if (c >= 0 && c < n_cols) {
            total += cost[static_cast<size_t>(r) * static_cast<size_t>(n_cols) +
                          static_cast<size_t>(c)];
        }
    }
    return {total, std::move(col_for_row)};
}

// Global bipartite Hungarian assignment with connected-component decomposition and global
// second-best ambiguity verification.
// `valid_edges[i]` holds `(cur_1based_idx, score)` for all hard-gate-passing candidates of row `i`
// (each valid `score` is finite and `< UNMATCHED_COST`).
static StrictFaceMatchResultCpp solve_bipartite_global_with_ambiguity(
    size_t n_src,
    size_t n_cur,
    const std::vector<std::vector<std::pair<int, double>>>& valid_edges) {
    StrictFaceMatchResultCpp out;
    out.matched_cur_index.assign(n_src, 0);
    out.is_ambiguous.assign(n_src, false);

    constexpr double UNMATCHED_COST = 10.0;
    constexpr double FORBIDDEN_COST = 100.0;
    constexpr double AMBIGUITY_MARGIN = 0.15;
    constexpr double AMBIGUITY_REL = 0.50;

    // Build reverse adjacency for connected-component decomposition of the sparse bipartite graph.
    std::vector<std::vector<size_t>> cur_to_src(n_cur);
    for (size_t i = 0; i < n_src; ++i) {
        for (const auto& [cj, _sc] : valid_edges[i]) {
            if (cj >= 1 && static_cast<size_t>(cj) < n_cur) {
                cur_to_src[static_cast<size_t>(cj)].push_back(i);
            }
        }
    }

    std::vector<bool> vis_src(n_src, false);
    std::vector<bool> vis_cur(n_cur, false);

    for (size_t start_i = 0; start_i < n_src; ++start_i) {
        if (vis_src[start_i]) {
            continue;
        }
        if (valid_edges[start_i].empty()) {
            vis_src[start_i] = true;
            out.unmatched_count += 1;
            continue;
        }

        // BFS to isolate connected bipartite component `(comp_src, comp_cur)`.
        std::vector<size_t> comp_src;
        std::vector<int> comp_cur;
        std::vector<size_t> q_src = {start_i};
        vis_src[start_i] = true;
        size_t qs = 0;
        while (qs < q_src.size()) {
            const size_t u = q_src[qs++];
            comp_src.push_back(u);
            for (const auto& [cj, _sc] : valid_edges[u]) {
                if (cj >= 1 && static_cast<size_t>(cj) < n_cur && !vis_cur[static_cast<size_t>(cj)]) {
                    vis_cur[static_cast<size_t>(cj)] = true;
                    comp_cur.push_back(cj);
                    for (size_t v : cur_to_src[static_cast<size_t>(cj)]) {
                        if (!vis_src[v]) {
                            vis_src[v] = true;
                            q_src.push_back(v);
                        }
                    }
                }
            }
        }

        // Guard against signed `int` overflow or runaway OOM on pathological huge dense components.
        if (comp_src.size() > 4096 || comp_cur.size() > 4096) {
            for (size_t gi : comp_src) {
                out.is_ambiguous[gi] = true;
                out.ambiguous_count += 1;
            }
            continue;
        }
        const int r_cnt = static_cast<int>(comp_src.size());
        const int c_cnt = static_cast<int>(comp_cur.size());
        const int total_cols = c_cnt + r_cnt; // Real target cols [0..c_cnt) + dummy unmatched cols [c_cnt..c_cnt+r_cnt)

        std::map<int, int> cur_to_local;
        for (int lc = 0; lc < c_cnt; ++lc) {
            cur_to_local[comp_cur[static_cast<size_t>(lc)]] = lc;
        }

        std::vector<double> cost(
            static_cast<size_t>(r_cnt) * static_cast<size_t>(total_cols),
            FORBIDDEN_COST);
        for (int lr = 0; lr < r_cnt; ++lr) {
            const size_t gi = comp_src[static_cast<size_t>(lr)];
            for (const auto& [cj, sc] : valid_edges[gi]) {
                auto it = cur_to_local.find(cj);
                if (it != cur_to_local.end() && std::isfinite(sc) && sc >= 0.0 && sc < UNMATCHED_COST) {
                    cost[static_cast<size_t>(lr) * static_cast<size_t>(total_cols) +
                         static_cast<size_t>(it->second)] = sc;
                }
            }
            // Dedicated unmatched dummy column for row `lr`
            cost[static_cast<size_t>(lr) * static_cast<size_t>(total_cols) +
                 static_cast<size_t>(c_cnt + lr)] = UNMATCHED_COST;
        }

        auto [opt_cost, opt_assign] = solve_hungarian_rect(r_cnt, total_cols, cost);

        // Global second-best ambiguity verification per matched edge:
        // If forbidding edge `(lr, lc)` admits an alternative global assignment within
        // `AMBIGUITY_MARGIN + edge_cost * AMBIGUITY_REL`, reject the ambiguous assignment(s)!
        std::vector<bool> local_ambig(static_cast<size_t>(r_cnt), false);
        for (int lr = 0; lr < r_cnt; ++lr) {
            const int lc = opt_assign[static_cast<size_t>(lr)];
            if (lc < 0 || lc >= c_cnt) {
                continue;
            }
            const size_t idx =
                static_cast<size_t>(lr) * static_cast<size_t>(total_cols) + static_cast<size_t>(lc);
            const double orig_c = cost[idx];
            cost[idx] = FORBIDDEN_COST;
            auto [alt_cost, alt_assign] = solve_hungarian_rect(r_cnt, total_cols, cost);
            cost[idx] = orig_c;

            const double margin = alt_cost - opt_cost;
            const double tol = AMBIGUITY_MARGIN + orig_c * AMBIGUITY_REL;
            // Distinguish genuine competing real face matches from simply dropping `(lr, lc)`
            // to its dummy unmatched column (`UNMATCHED_COST = 10.0`) with zero real competitors!
            bool competitor_took_lc = false;
            for (int other = 0; other < r_cnt; ++other) {
                if (other != lr && alt_assign[static_cast<size_t>(other)] == lc) {
                    competitor_took_lc = true;
                    break;
                }
            }
            const bool row_matched_other_real =
                alt_assign[static_cast<size_t>(lr)] >= 0 &&
                alt_assign[static_cast<size_t>(lr)] < c_cnt;
            if ((row_matched_other_real || competitor_took_lc) && margin <= tol) {
                local_ambig[static_cast<size_t>(lr)] = true;
                // Any competing source row that took over `lc` in the near-tied alternative is also ambiguous.
                for (int other = 0; other < r_cnt; ++other) {
                    if (other != lr && alt_assign[static_cast<size_t>(other)] == lc) {
                        local_ambig[static_cast<size_t>(other)] = true;
                    }
                }
            }
        }

        for (int lr = 0; lr < r_cnt; ++lr) {
            const size_t gi = comp_src[static_cast<size_t>(lr)];
            const int lc = opt_assign[static_cast<size_t>(lr)];
            if (local_ambig[static_cast<size_t>(lr)]) {
                out.is_ambiguous[gi] = true;
                out.ambiguous_count += 1;
            } else if (lc >= 0 && lc < c_cnt) {
                out.matched_cur_index[gi] = comp_cur[static_cast<size_t>(lc)];
                out.matched_count += 1;
            } else {
                out.unmatched_count += 1;
            }
        }
    }

    return out;
}

// Strict global 1:1 face matcher for ShapeFix_Shape history bridging:
// - Enforces exact surface-type equality, mandatory normals on BOTH faces, mandatory curvature on
//   curved faces, exact wire/hole count, tight centroid/area/perimeter/isoperimetric gates,
//   curve-class compatibility, and bidirectional boundary Hausdorff distance.
// - Solves global minimum-cost bipartite assignment via exact Kuhn-Munkres (Hungarian) algorithm
//   with connected-component decomposition and global second-best ambiguity rejection.
static StrictFaceMatchResultCpp match_healed_faces_strict(
    const std::vector<FaceMatchGeomCpp>& src_geoms,
    const std::vector<FaceMatchGeomCpp>& cur_geoms,
    const std::vector<bool>& cur_already_claimed,
    double char_scale_mm) {
    const size_t n_src = src_geoms.size();
    const size_t n_cur = cur_geoms.size();

    const double max_centroid_dist = std::clamp(0.002 * std::max(char_scale_mm, 1e-3), 0.005, 0.20);
    const double max_boundary_hausdorff = std::max(max_centroid_dist * 1.5, 0.01);
    constexpr double MAX_REL_AREA = 0.02;
    constexpr double MAX_REL_PERIM = 0.02;
    constexpr double MAX_ISOPERIM_DELTA = 0.03;
    constexpr double MIN_NORMAL_DOT = 0.9996; // ~1.62 deg max normal tilt
    constexpr double MAX_REL_CURV = 0.05;

    std::vector<std::vector<std::pair<int, double>>> valid_edges(n_src);

    for (size_t i = 0; i < n_src; ++i) {
        const auto& sg = src_geoms[i];
        if (!sg.valid) {
            continue;
        }
        for (size_t j = 1; j < n_cur; ++j) {
            if (j < cur_already_claimed.size() && cur_already_claimed[j]) {
                continue;
            }
            const auto& cg = cur_geoms[j];
            if (!cg.valid) {
                continue;
            }
            // Hard Gate 1: exact surface type equality (no soft penalty fallback!).
            if (sg.stype != cg.stype) {
                continue;
            }
            // Hard Gate 2: mandatory normal & curved-surface curvature prerequisites (NEVER skip!).
            if (!check_healing_geom_prerequisites_cpp(
                    sg.stype == GeomAbs_Plane,
                    sg.has_normal,
                    cg.has_normal,
                    sg.has_curvature,
                    cg.has_curvature)) {
                continue;
            }
            // Hard Gate 3: exact boundary wire/loop count (outer + inner hole loops must match!).
            if (sg.wire_count != cg.wire_count) {
                continue;
            }
            // Hard Gate 4: curve-class compatibility (rejects all-linear polygon vs all-circular disk).
            bool shared_curve_class = false;
            for (int ck = 0; ck < 4; ++ck) {
                if (sg.curve_hist[ck] > 0 && cg.curve_hist[ck] > 0) {
                    shared_curve_class = true;
                    break;
                }
            }
            if (!shared_curve_class) {
                continue;
            }
            // Hard Gate 5: centroid distance within tight scale-aware acceptance radius.
            const double d_c = sg.centroid.Distance(cg.centroid);
            if (!std::isfinite(d_c) || d_c > max_centroid_dist) {
                continue;
            }
            // Hard Gate 6: relative area difference <= 2%.
            const double area_denom = std::max(1e-9, std::max(sg.area, cg.area));
            const double rel_a = std::abs(sg.area - cg.area) / area_denom;
            if (!std::isfinite(rel_a) || rel_a > MAX_REL_AREA) {
                continue;
            }
            // Hard Gate 7: relative boundary perimeter <= 2% & isoperimetric shape factor <= 0.03.
            const double perim_denom = std::max(1e-9, std::max(sg.perimeter_mm, cg.perimeter_mm));
            const double rel_p = std::abs(sg.perimeter_mm - cg.perimeter_mm) / perim_denom;
            if (!std::isfinite(rel_p) || rel_p > MAX_REL_PERIM) {
                continue;
            }
            const double iso_delta = std::abs(sg.isoperimetric_ratio - cg.isoperimetric_ratio);
            if (!std::isfinite(iso_delta) || iso_delta > MAX_ISOPERIM_DELTA) {
                continue;
            }
            // Hard Gate 8: surface normal alignment (dot >= 0.9996, ~1.62 deg).
            const double dot_n = sg.normal.Dot(cg.normal);
            if (!std::isfinite(dot_n) || dot_n < MIN_NORMAL_DOT) {
                continue;
            }
            const double normal_term = (1.0 - std::min(1.0, dot_n)) / (1.0 - MIN_NORMAL_DOT);

            // Hard Gate 9: mean curvature consistency for curved faces (<= 5%).
            double curv_term = 0.0;
            if (sg.stype != GeomAbs_Plane) {
                const double h_scale = std::max(std::abs(sg.mean_curvature), std::abs(cg.mean_curvature));
                if (h_scale > 1e-6) {
                    const double rel_h = std::abs(sg.mean_curvature - cg.mean_curvature) / h_scale;
                    if (!std::isfinite(rel_h) || rel_h > MAX_REL_CURV) {
                        continue;
                    }
                    curv_term = rel_h / MAX_REL_CURV;
                }
            }
            // Hard Gate 10: bidirectional boundary Hausdorff distance (rejects rotated/shifted contours
            // and shifted inner holes even when area, centroid, perimeter, and wire count match!).
            const double d_haus = bidirectional_boundary_hausdorff_mm(
                sg.boundary_samples, cg.boundary_samples);
            if (!std::isfinite(d_haus) || d_haus > max_boundary_hausdorff) {
                continue;
            }
            const double score =
                (d_c / max_centroid_dist) +
                (rel_a / MAX_REL_AREA) +
                (rel_p / MAX_REL_PERIM) +
                normal_term +
                curv_term +
                (d_haus / max_boundary_hausdorff);
            if (std::isfinite(score)) {
                valid_edges[i].push_back({static_cast<int>(j), score});
            }
        }
    }

    return solve_bipartite_global_with_ambiguity(n_src, n_cur, valid_edges);
}

static TopoDS_Shape heal_copy_recording_history(
    const TopoDS_Shape& orig,
    Handle(BRepTools_History)& io_pre_hist,
    const GeometryTolerancePolicyCpp& policy,
    uint32_t* out_ambiguous_faces = nullptr,
    uint32_t* out_unmatched_faces = nullptr) {
    if (orig.IsNull()) {
        return orig;
    }
    Handle(BRepTools_History) local_hist = new BRepTools_History();
    BRepBuilderAPI_Copy cp(orig, Standard_True);
    TopoDS_Shape cur = orig;
    if (cp.IsDone() && !cp.Shape().IsNull()) {
        cur = cp.Shape();
        TopTools_ListOfShape cp_args;
        cp_args.Append(orig);
        local_hist->Merge(cp_args, cp);
    }

    const ShapeFixBudgetCpp budget = compute_shape_fix_budget_from_policy(policy);
    const ShapePreservationSnapshotCpp pre_heal_snap = capture_preservation_snapshot(cur, 1e-12);
    Handle(ShapeFix_Shape) fix = new ShapeFix_Shape(cur);
    apply_shape_fix_budget(fix, budget);
    fix->Perform();
    if (!fix->Shape().IsNull()) {
        const TopoDS_Shape& cand = fix->Shape();
        const ShapePreservationSnapshotCpp post_heal_snap = capture_preservation_snapshot(cand, 1e-12);
        const bool preserved = (pre_heal_snap.solid_count == 0)
            ? (post_heal_snap.max_tol_mm <= std::max(budget.max_tol_mm, pre_heal_snap.max_tol_mm * 1.1 + 1e-7))
            : check_shape_preservation(pre_heal_snap, post_heal_snap, budget.max_tol_mm, true);
        if (preserved) {
            cur = cand;
            if (!fix->Context().IsNull() && !fix->Context()->History().IsNull()) {
                local_hist->Merge(fix->Context()->History());
            }
        }
    }

    // Bridge any intermediate face replaced by ShapeFix_Shape outside Context()->History()
    // using strict global 1:1 matching with hard geometric thresholds & ambiguity rejection.
    // Unmatched or ambiguous faces are explicitly recorded as Removed (never force-assigned!).
    TopTools_IndexedMapOfShape orig_faces, cur_faces;
    TopExp::MapShapes(orig, TopAbs_FACE, orig_faces);
    TopExp::MapShapes(cur, TopAbs_FACE, cur_faces);
    if (!orig_faces.IsEmpty() && !cur_faces.IsEmpty()) {
        std::vector<bool> claimed_cur(static_cast<size_t>(cur_faces.Extent()) + 1, false);
        for (int i = 1; i <= orig_faces.Extent(); ++i) {
            const TopoDS_Shape& of = orig_faces(i);
            if (local_hist->IsRemoved(of)) {
                continue;
            }
            const TopTools_ListOfShape& mods = local_hist->Modified(of);
            if (!mods.IsEmpty()) {
                for (TopTools_ListOfShape::Iterator it(mods); it.More(); it.Next()) {
                    int idx = cur_faces.FindIndex(it.Value());
                    if (idx >= 1) {
                        claimed_cur[static_cast<size_t>(idx)] = true;
                    }
                }
            } else {
                int idx = cur_faces.FindIndex(of);
                if (idx >= 1) {
                    claimed_cur[static_cast<size_t>(idx)] = true;
                }
            }
        }

        // Collect all dangling source/intermediate faces that disappeared from `cur_faces`.
        std::vector<TopoDS_Shape> missing_targets;
        for (int i = 1; i <= orig_faces.Extent(); ++i) {
            const TopoDS_Shape& of = orig_faces(i);
            if (local_hist->IsRemoved(of)) {
                continue;
            }
            const TopTools_ListOfShape& mods = local_hist->Modified(of);
            if (!mods.IsEmpty()) {
                for (TopTools_ListOfShape::Iterator it(mods); it.More(); it.Next()) {
                    if (it.Value().ShapeType() == TopAbs_FACE &&
                        cur_faces.FindIndex(it.Value()) == 0) {
                        missing_targets.push_back(it.Value());
                    }
                }
            } else if (cur_faces.FindIndex(of) == 0) {
                missing_targets.push_back(of);
            }
        }

        if (!missing_targets.empty()) {
            Bnd_Box bb;
            BRepBndLib::Add(orig, bb, Standard_False);
            double char_scale_mm = 10.0;
            if (!bb.IsVoid()) {
                double xmin = 0.0, ymin = 0.0, zmin = 0.0, xmax = 0.0, ymax = 0.0, zmax = 0.0;
                bb.Get(xmin, ymin, zmin, xmax, ymax, zmax);
                const double dx = xmax - xmin;
                const double dy = ymax - ymin;
                const double dz = zmax - zmin;
                const double diag = std::sqrt(dx * dx + dy * dy + dz * dz);
                if (std::isfinite(diag) && diag > 1e-6) {
                    char_scale_mm = diag;
                }
            }

            std::vector<FaceMatchGeomCpp> src_geoms;
            src_geoms.reserve(missing_targets.size());
            for (const auto& mt : missing_targets) {
                src_geoms.push_back(extract_face_match_geom(TopoDS::Face(mt)));
            }
            std::vector<FaceMatchGeomCpp> cur_geoms(static_cast<size_t>(cur_faces.Extent()) + 1);
            for (int j = 1; j <= cur_faces.Extent(); ++j) {
                if (!claimed_cur[static_cast<size_t>(j)]) {
                    cur_geoms[static_cast<size_t>(j)] =
                        extract_face_match_geom(TopoDS::Face(cur_faces(j)));
                }
            }

            StrictFaceMatchResultCpp match = match_healed_faces_strict(
                src_geoms, cur_geoms, claimed_cur, char_scale_mm);
            if (out_ambiguous_faces != nullptr) {
                *out_ambiguous_faces += match.ambiguous_count;
            }
            if (out_unmatched_faces != nullptr) {
                *out_unmatched_faces += match.unmatched_count;
            }

            Handle(BRepTools_History) bridge_hist = new BRepTools_History();
            for (size_t k = 0; k < missing_targets.size(); ++k) {
                const int bj = match.matched_cur_index[k];
                if (bj >= 1 && bj <= cur_faces.Extent()) {
                    bridge_hist->ReplaceModified(missing_targets[k], cur_faces(bj));
                } else {
                    // Explicitly mark unverified/ambiguous/deleted face as Removed in history
                    // so downstream TNP never inherits a fabricated identity.
                    bridge_hist->Remove(missing_targets[k]);
                }
            }
            local_hist->Merge(bridge_hist);
        }
    }

    if (io_pre_hist.IsNull()) {
        io_pre_hist = local_hist;
    } else {
        io_pre_hist->Merge(local_hist);
    }
    return cur;
}

template <typename Op>
static constexpr BooleanOpKindCpp infer_boolean_op_kind() {
    if constexpr (std::is_same<Op, BRepAlgoAPI_Fuse>::value) {
        return BooleanOpKindCpp::Fuse;
    } else if constexpr (std::is_same<Op, BRepAlgoAPI_Cut>::value) {
        return BooleanOpKindCpp::Cut;
    } else if constexpr (std::is_same<Op, BRepAlgoAPI_Common>::value) {
        return BooleanOpKindCpp::Common;
    } else {
        return BooleanOpKindCpp::Unspecified;
    }
}

template <typename Op>
static std::unique_ptr<ShapeHandle> run_boolean_with_healing(
    const TopoDS_Shape& a,
    const TopoDS_Shape& b,
    const char* op_name,
    bool allow_floating_origin = true) {
    occt_throw_if_cancelled(op_name);
    if (a.IsNull() || b.IsNull()) {
        throw std::runtime_error(std::string("E_NULL_SHAPE|") + op_name + ": Quellgeometrie ist leer");
    }

    gp_Vec fo_shift;
    if (allow_floating_origin && compute_floating_origin_shift(a, &b, nullptr, fo_shift)) {
        std::vector<uint32_t> a_to_local, b_to_local;
        TopoDS_Shape local_a = translate_shape_exact(a, -fo_shift, &a_to_local);
        TopoDS_Shape local_b = translate_shape_exact(b, -fo_shift, &b_to_local);
        TopTools_IndexedMapOfShape la_faces, lb_faces;
        TopExp::MapShapes(local_a, TopAbs_FACE, la_faces);
        TopExp::MapShapes(local_b, TopAbs_FACE, lb_faces);
        std::vector<uint32_t> local_a_to_orig =
            invert_face_id_map(a_to_local, static_cast<size_t>(la_faces.Extent()));
        std::vector<uint32_t> local_b_to_orig =
            invert_face_id_map(b_to_local, static_cast<size_t>(lb_faces.Extent()));

        auto local_res = run_boolean_with_healing<Op>(local_a, local_b, op_name, false);
        std::vector<uint32_t> res_to_world;
        TopoDS_Shape world_shape = translate_shape_exact(local_res->shape, fo_shift, &res_to_world);
        if (!BRepCheck_Analyzer(world_shape).IsValid()) {
            throw std::runtime_error(
                std::string("E_INVALID_SHAPE|") + op_name +
                ": Rücktransformation aus lokalem Floating-Origin-Koordinatensystem ergab ungültige B-Rep");
        }
        remap_handle_after_floating_origin(
            *local_res, world_shape, res_to_world, local_a_to_orig, local_b_to_orig);
        return local_res;
    }

    const GeometryTolerancePolicyCpp policy = compute_geometry_tolerance_policy(a, &b, nullptr);
    const BooleanOpKindCpp op_kind = infer_boolean_op_kind<Op>();

    auto try_stage = [&](const TopoDS_Shape& lhs,
                         const TopoDS_Shape& rhs,
                         double fuzzy,
                         uint32_t stage_idx,
                         bool healed,
                         uint32_t heal_ambig,
                         uint32_t heal_unmatched,
                         const TopoDS_Shape* orig_a = nullptr,
                         const TopoDS_Shape* orig_b = nullptr,
                         const Handle(BRepTools_History)& pre_hist = Handle(BRepTools_History)())
        -> std::unique_ptr<ShapeHandle> {
        occt_throw_if_cancelled(op_name);
        TopTools_ListOfShape args;
        args.Append(lhs);
        TopTools_ListOfShape tools;
        tools.Append(rhs);

        Op op;
        op.SetArguments(args);
        op.SetTools(tools);
        op.SetNonDestructive(Standard_True);
        op.SetRunParallel(Standard_True);
        op.SetFuzzyValue(fuzzy);
        Handle(Message_ProgressIndicator) prog;
        op.Build(make_cancel_progress_range(prog));
        occt_throw_if_cancelled(op_name);
        if (!op.IsDone() || op.HasErrors()) {
            throw std::runtime_error(
                std::string("E_BOOLEAN_FAILED|") + op_name + " failed (fuzzy=" + std::to_string(fuzzy) + ")");
        }
        Handle(BRepTools_History) hist = op.History();
        if (!pre_hist.IsNull()) {
            Handle(BRepTools_History) composed = new BRepTools_History();
            composed->Merge(pre_hist);
            if (!hist.IsNull()) {
                composed->Merge(hist);
            }
            hist = composed;
        }
        auto res = finalize_boolean_result(
            op.Shape(),
            op_name,
            (orig_a != nullptr) ? orig_a : &lhs,
            (orig_b != nullptr) ? orig_b : &rhs,
            hist,
            nullptr,
            op_kind,
            fuzzy);
        res->boolean_recovery.used_boolean = true;
        res->boolean_recovery.stage_used = stage_idx;
        res->boolean_recovery.healing_applied = healed;
        res->boolean_recovery.fuzzy_used_mm = fuzzy;
        res->boolean_recovery.max_allowed_fuzzy_mm = policy.max_allowed_fuzzy_mm;
        res->boolean_recovery.min_edge_length_mm = policy.min_edge_length_mm;
        res->boolean_recovery.model_scale_mm = policy.model_scale_mm;
        res->boolean_recovery.max_existing_tol_mm = policy.max_existing_tol_mm;
        res->boolean_recovery.min_gap_guard_mm = policy.min_gap_guard_mm;
        res->boolean_recovery.healing_ambiguous_faces = heal_ambig;
        res->boolean_recovery.healing_unmatched_faces = heal_unmatched;
        return res;
    };

    std::string last_error;
    double prev_fuzzy = -1.0;
    for (uint32_t si = 0; si < 3; ++si) {
        const double fuzzy = policy.stage_fuzzies[si];
        if (prev_fuzzy > 0.0 && std::abs(fuzzy - prev_fuzzy) <= 1e-12) {
            continue;
        }
        prev_fuzzy = fuzzy;
        try {
            return try_stage(a, b, fuzzy, si + 1, false, 0, 0);
        } catch (const OcctCancelledError&) {
            throw;
        } catch (const Standard_Failure& ex) {
            last_error = std::string("E_BOOLEAN_FAILED|") + op_name + ": " + occt_err_msg(ex);
        } catch (const std::exception& ex) {
            last_error = ex.what();
        }
    }

    // Attempt 4: heal deep copies of `a` and `b` via policy-bounded history-preserving ShapeFix_Shape,
    // then retry strictly within `policy.max_allowed_fuzzy_mm` (never hardcoded 5e-4 or 1.0!).
    occt_throw_if_cancelled(op_name);
    try {
        Handle(BRepTools_History) pre_hist;
        uint32_t heal_ambig = 0;
        uint32_t heal_unmatched = 0;
        TopoDS_Shape fixed_a = heal_copy_recording_history(a, pre_hist, policy, &heal_ambig, &heal_unmatched);
        occt_throw_if_cancelled(op_name);
        TopoDS_Shape fixed_b = heal_copy_recording_history(b, pre_hist, policy, &heal_ambig, &heal_unmatched);
        return try_stage(
            fixed_a, fixed_b, policy.max_allowed_fuzzy_mm, 4, true,
            heal_ambig, heal_unmatched, &a, &b, pre_hist);
    } catch (const OcctCancelledError&) {
        throw;
    } catch (const Standard_Failure& ex) {
        last_error = std::string("E_BOOLEAN_FAILED|") + op_name + ": " + occt_err_msg(ex);
    } catch (const std::exception& ex) {
        last_error = ex.what();
    }

    if (last_error.empty()) {
        last_error = std::string("E_BOOLEAN_FAILED|") + op_name + " failed after 4 policy-bounded recovery stages";
    }
    throw std::runtime_error(last_error);
}

template <typename Op>
static std::unique_ptr<ShapeHandle> run_batch_boolean_with_healing(
    const TopoDS_Shape& base,
    const TopTools_ListOfShape& tool_list,
    const char* op_name,
    bool allow_floating_origin = true) {
    occt_throw_if_cancelled(op_name);
    if (base.IsNull()) {
        throw std::runtime_error(std::string("E_NULL_SHAPE|") + op_name + ": Quellgeometrie ist leer");
    }
    if (tool_list.IsEmpty()) {
        auto res = finalize_solid(base, op_name);
        attach_identity_history(*res);
        return res;
    }

    gp_Vec fo_shift;
    if (allow_floating_origin && compute_floating_origin_shift(base, nullptr, &tool_list, fo_shift)) {
        std::vector<uint32_t> base_to_local;
        TopoDS_Shape local_base = translate_shape_exact(base, -fo_shift, &base_to_local);
        TopTools_IndexedMapOfShape lb_faces;
        TopExp::MapShapes(local_base, TopAbs_FACE, lb_faces);
        std::vector<uint32_t> local_base_to_orig =
            invert_face_id_map(base_to_local, static_cast<size_t>(lb_faces.Extent()));

        TopTools_ListOfShape local_tools;
        TopoDS_Compound orig_b_comp, local_b_comp;
        BRep_Builder bb;
        bb.MakeCompound(orig_b_comp);
        bb.MakeCompound(local_b_comp);
        std::vector<std::tuple<TopoDS_Shape, TopoDS_Shape, std::vector<uint32_t>>> tool_maps;
        for (TopTools_ListOfShape::Iterator it(tool_list); it.More(); it.Next()) {
            if (!it.Value().IsNull()) {
                std::vector<uint32_t> t_to_local;
                TopoDS_Shape lt = translate_shape_exact(it.Value(), -fo_shift, &t_to_local);
                local_tools.Append(lt);
                bb.Add(orig_b_comp, it.Value());
                bb.Add(local_b_comp, lt);
                tool_maps.emplace_back(it.Value(), lt, std::move(t_to_local));
            }
        }
        TopTools_IndexedMapOfShape orig_b_faces, local_b_faces;
        TopExp::MapShapes(orig_b_comp, TopAbs_FACE, orig_b_faces);
        TopExp::MapShapes(local_b_comp, TopAbs_FACE, local_b_faces);
        std::vector<uint32_t> local_b_to_orig(static_cast<size_t>(local_b_faces.Extent()) + 1, 0);
        for (const auto& entry : tool_maps) {
            const TopoDS_Shape& ot = std::get<0>(entry);
            const TopoDS_Shape& lt = std::get<1>(entry);
            const std::vector<uint32_t>& t_to_local = std::get<2>(entry);
            TopTools_IndexedMapOfShape ot_faces, lt_faces;
            TopExp::MapShapes(ot, TopAbs_FACE, ot_faces);
            TopExp::MapShapes(lt, TopAbs_FACE, lt_faces);
            for (int fi = 1; fi <= ot_faces.Extent(); ++fi) {
                const uint32_t l_idx = (static_cast<size_t>(fi) < t_to_local.size())
                    ? t_to_local[static_cast<size_t>(fi)]
                    : 0;
                if (l_idx >= 1 && static_cast<int>(l_idx) <= lt_faces.Extent()) {
                    const int comp_orig_id = orig_b_faces.FindIndex(ot_faces(fi));
                    const int comp_local_id = local_b_faces.FindIndex(lt_faces(static_cast<int>(l_idx)));
                    if (comp_orig_id >= 1 && comp_local_id >= 1 &&
                        static_cast<size_t>(comp_local_id) < local_b_to_orig.size()) {
                        local_b_to_orig[static_cast<size_t>(comp_local_id)] =
                            static_cast<uint32_t>(comp_orig_id);
                    }
                }
            }
        }

        auto local_res = run_batch_boolean_with_healing<Op>(local_base, local_tools, op_name, false);
        std::vector<uint32_t> res_to_world;
        TopoDS_Shape world_shape = translate_shape_exact(local_res->shape, fo_shift, &res_to_world);
        if (!BRepCheck_Analyzer(world_shape).IsValid()) {
            throw std::runtime_error(
                std::string("E_INVALID_SHAPE|") + op_name +
                ": Rücktransformation aus lokalem Floating-Origin-Koordinatensystem ergab ungültige B-Rep");
        }
        remap_handle_after_floating_origin(
            *local_res, world_shape, res_to_world, local_base_to_orig, local_b_to_orig);
        return local_res;
    }

    const GeometryTolerancePolicyCpp policy = compute_geometry_tolerance_policy(base, nullptr, &tool_list);
    const BooleanOpKindCpp op_kind = infer_boolean_op_kind<Op>();

    auto try_batch_stage = [&](const TopoDS_Shape& lhs,
                               const TopTools_ListOfShape& rhs,
                               double fuzzy,
                               uint32_t stage_idx,
                               bool healed,
                               uint32_t heal_ambig,
                               uint32_t heal_unmatched,
                               const TopoDS_Shape* orig_base = nullptr,
                               const TopTools_ListOfShape* orig_tools = nullptr,
                               const Handle(BRepTools_History)& pre_hist = Handle(BRepTools_History)())
        -> std::unique_ptr<ShapeHandle> {
        occt_throw_if_cancelled(op_name);
        TopTools_ListOfShape args;
        args.Append(lhs);

        Op op;
        op.SetArguments(args);
        op.SetTools(rhs);
        op.SetNonDestructive(Standard_True);
        op.SetRunParallel(Standard_True);
        op.SetFuzzyValue(fuzzy);
        Handle(Message_ProgressIndicator) prog;
        op.Build(make_cancel_progress_range(prog));
        occt_throw_if_cancelled(op_name);
        if (!op.IsDone() || op.HasErrors() || op.Shape().IsNull()) {
            throw std::runtime_error(
                std::string("E_BOOLEAN_FAILED|") + op_name + " batch failed (fuzzy=" + std::to_string(fuzzy) + ")");
        }
        Handle(BRepTools_History) hist = op.History();
        if (!pre_hist.IsNull()) {
            Handle(BRepTools_History) composed = new BRepTools_History();
            composed->Merge(pre_hist);
            if (!hist.IsNull()) {
                composed->Merge(hist);
            }
            hist = composed;
        }
        auto res = finalize_boolean_result(
            op.Shape(),
            op_name,
            (orig_base != nullptr) ? orig_base : &lhs,
            nullptr,
            hist,
            (orig_tools != nullptr) ? orig_tools : &rhs,
            op_kind,
            fuzzy);
        res->boolean_recovery.used_boolean = true;
        res->boolean_recovery.stage_used = stage_idx;
        res->boolean_recovery.healing_applied = healed;
        res->boolean_recovery.fuzzy_used_mm = fuzzy;
        res->boolean_recovery.max_allowed_fuzzy_mm = policy.max_allowed_fuzzy_mm;
        res->boolean_recovery.min_edge_length_mm = policy.min_edge_length_mm;
        res->boolean_recovery.model_scale_mm = policy.model_scale_mm;
        res->boolean_recovery.max_existing_tol_mm = policy.max_existing_tol_mm;
        res->boolean_recovery.min_gap_guard_mm = policy.min_gap_guard_mm;
        res->boolean_recovery.healing_ambiguous_faces = heal_ambig;
        res->boolean_recovery.healing_unmatched_faces = heal_unmatched;
        return res;
    };

    std::string last_error;
    double prev_fuzzy = -1.0;
    for (uint32_t si = 0; si < 3; ++si) {
        const double fuzzy = policy.stage_fuzzies[si];
        if (prev_fuzzy > 0.0 && std::abs(fuzzy - prev_fuzzy) <= 1e-12) {
            continue;
        }
        prev_fuzzy = fuzzy;
        try {
            return try_batch_stage(base, tool_list, fuzzy, si + 1, false, 0, 0);
        } catch (const OcctCancelledError&) {
            throw;
        } catch (const Standard_Failure& ex) {
            last_error = std::string("E_BOOLEAN_FAILED|") + op_name + ": " + occt_err_msg(ex);
        } catch (const std::exception& ex) {
            last_error = ex.what();
        }
    }

    // Attempt 4: heal deep copies of base and every tool via policy-bounded history-preserving healing,
    // then retry strictly within `policy.max_allowed_fuzzy_mm`.
    occt_throw_if_cancelled(op_name);
    try {
        Handle(BRepTools_History) pre_hist;
        uint32_t heal_ambig = 0;
        uint32_t heal_unmatched = 0;
        TopoDS_Shape fixed_base = heal_copy_recording_history(base, pre_hist, policy, &heal_ambig, &heal_unmatched);
        TopTools_ListOfShape fixed_tools;
        for (TopTools_ListOfShape::Iterator it(tool_list); it.More(); it.Next()) {
            occt_throw_if_cancelled(op_name);
            if (!it.Value().IsNull()) {
                fixed_tools.Append(
                    heal_copy_recording_history(it.Value(), pre_hist, policy, &heal_ambig, &heal_unmatched));
            }
        }
        if (fixed_tools.IsEmpty()) {
            Handle(BRepTools_History) fin_hist;
            auto res = finalize_solid(fixed_base, op_name, &fin_hist);
            if (!pre_hist.IsNull()) {
                if (!fin_hist.IsNull()) {
                    pre_hist->Merge(fin_hist);
                }
                attach_brep_tools_history(*res, base, TopoDS_Shape(), pre_hist);
            }
            return res;
        }
        return try_batch_stage(
            fixed_base, fixed_tools, policy.max_allowed_fuzzy_mm, 4, true,
            heal_ambig, heal_unmatched, &base, &tool_list, pre_hist);
    } catch (const OcctCancelledError&) {
        throw;
    } catch (const Standard_Failure& ex) {
        last_error = std::string("E_BOOLEAN_FAILED|") + op_name + ": " + occt_err_msg(ex);
    } catch (const std::exception& ex) {
        last_error = ex.what();
    }

    if (last_error.empty()) {
        last_error = std::string("E_BOOLEAN_FAILED|") + op_name + " batch failed after 4 policy-bounded recovery stages";
    }
    throw std::runtime_error(last_error);
}

std::unique_ptr<ShapeHandle> boolean_fuse(const ShapeHandle& a, const ShapeHandle& b) {
    OcctScopedLock lock(g_occt_kernel_mutex, "BooleanFuse");
    try {
        return run_boolean_with_healing<BRepAlgoAPI_Fuse>(a.shape, b.shape, "BooleanFuse");
    } OCCT_FFI_CATCH_ALL("E_BOOLEAN_FAILED", "BooleanFuse")
}

std::unique_ptr<ShapeHandle> boolean_cut(const ShapeHandle& a, const ShapeHandle& b) {
    OcctScopedLock lock(g_occt_kernel_mutex, "BooleanCut");
    try {
        return run_boolean_with_healing<BRepAlgoAPI_Cut>(a.shape, b.shape, "BooleanCut");
    } OCCT_FFI_CATCH_ALL("E_BOOLEAN_FAILED", "BooleanCut")
}

std::unique_ptr<ShapeHandle> boolean_common(const ShapeHandle& a, const ShapeHandle& b) {
    OcctScopedLock lock(g_occt_kernel_mutex, "BooleanCommon");
    try {
        return run_boolean_with_healing<BRepAlgoAPI_Common>(a.shape, b.shape, "BooleanCommon");
    } OCCT_FFI_CATCH_ALL("E_BOOLEAN_FAILED", "BooleanCommon")
}

static uint32_t count_subshapes(const TopoDS_Shape& s, TopAbs_ShapeEnum kind);

std::unique_ptr<ShapeHandle> unify_same_domain_shape(const ShapeHandle& shape) {
    OcctScopedLock lock(g_occt_kernel_mutex, "UnifySameDomain");
    if (shape.shape.IsNull()) {
        throw std::runtime_error("E_NULL_SHAPE|UnifySameDomain: Quellgeometrie ist leer");
    }
    try {
        Handle(BRepTools_History) unify_hist;
        TopoDS_Shape unified = unify_same_domain_guarded(shape.shape, -1.0, &unify_hist);
        Handle(BRepTools_History) fix_hist;
        auto res = finalize_solid(unified, "UnifySameDomain", &fix_hist);
        if (unified.IsSame(shape.shape) && fix_hist.IsNull()) {
            attach_identity_history(*res);
        } else {
            Handle(BRepTools_History) combined = new BRepTools_History();
            if (!unify_hist.IsNull()) {
                combined->Merge(unify_hist);
            }
            if (!fix_hist.IsNull()) {
                combined->Merge(fix_hist);
            }
            attach_brep_tools_history(*res, shape.shape, TopoDS_Shape(), combined);
            if (res->face_history.empty() &&
                count_subshapes(shape.shape, TopAbs_FACE) == count_subshapes(res->shape, TopAbs_FACE)) {
                attach_identity_history(*res);
            }
        }
        return res;
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(std::string("E_OPERATION_FAILED|OCCT UnifySameDomain error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in unify_same_domain_shape");
    }
}

std::unique_ptr<ShapeBatchBuilder> new_shape_batch_builder() {
    OcctScopedLock lock(g_occt_kernel_mutex, "NewShapeBatchBuilder");
    try {
        return std::make_unique<ShapeBatchBuilder>();
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(
            std::string("E_OPERATION_FAILED|OCCT ShapeBatchBuilder init error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in new_shape_batch_builder");
    }
}

void add_shape_to_batch(ShapeBatchBuilder& batch, const ShapeHandle& shape) {
    OcctScopedLock lock(g_occt_kernel_mutex, "AddShapeToBatch");
    try {
        if (!shape.shape.IsNull()) {
            batch.shapes.Append(shape.shape);
            batch.estimated_bytes += shape.estimated_retire_bytes();
        }
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(
            std::string("E_OPERATION_FAILED|OCCT add_shape_to_batch error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in add_shape_to_batch");
    }
}

std::unique_ptr<ShapeHandle> fuse_many_shapes(
    const ShapeHandle& base,
    const ShapeBatchBuilder& tools) {
    OcctScopedLock lock(g_occt_kernel_mutex, "BooleanFuseMany");
    try {
        return run_batch_boolean_with_healing<BRepAlgoAPI_Fuse>(base.shape, tools.shapes, "BooleanFuseMany");
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(
            std::string("E_BOOLEAN_FAILED|OCCT BooleanFuseMany error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_BOOLEAN_FAILED|Unknown C++ exception in fuse_many_shapes");
    }
}

std::unique_ptr<ShapeHandle> cut_many_shapes(
    const ShapeHandle& base,
    const ShapeBatchBuilder& tools) {
    OcctScopedLock lock(g_occt_kernel_mutex, "BooleanCutMany");
    try {
        return run_batch_boolean_with_healing<BRepAlgoAPI_Cut>(base.shape, tools.shapes, "BooleanCutMany");
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(
            std::string("E_BOOLEAN_FAILED|OCCT BooleanCutMany error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_BOOLEAN_FAILED|Unknown C++ exception in cut_many_shapes");
    }
}

static bool has_any_solid(const TopoDS_Shape& s) {
    if (s.IsNull()) return false;
    TopExp_Explorer exp(s, TopAbs_SOLID);
    return exp.More() == Standard_True;
}

static double shape_volume(const TopoDS_Shape& s) {
    if (s.IsNull()) return 0.0;
    GProp_GProps props(shape_bbox_center_safe(s));
    BRepGProp::VolumeProperties(s, props);
    return std::isfinite(props.Mass()) ? props.Mass() : 0.0;
}

static uint32_t count_subshapes(const TopoDS_Shape& s, TopAbs_ShapeEnum kind) {
    if (s.IsNull()) return 0;
    TopTools_IndexedMapOfShape m;
    TopExp::MapShapes(s, kind, m);
    return static_cast<uint32_t>(m.Extent());
}

std::unique_ptr<ShapeHandle> deep_heal_shape(
    const ShapeHandle& shape,
    DeepHealFfiResult& report) {
    OcctScopedLock lock(g_occt_kernel_mutex, "DeepHeal");
    report = DeepHealFfiResult{};
    if (shape.shape.IsNull()) {
        report.error = rust::String("DeepHeal: Quellgeometrie ist leer");
        throw std::runtime_error("E_NULL_SHAPE|DeepHeal: Quellgeometrie ist leer");
    }

    try {
        // 1. Measure baseline topology, validity, tolerance budget, and preservation snapshot
        report.before_faces = count_subshapes(shape.shape, TopAbs_FACE);
        report.before_edges = count_subshapes(shape.shape, TopAbs_EDGE);
        report.was_valid_before = (BRepCheck_Analyzer(shape.shape).IsValid() == Standard_True);
        double v_before = shape_volume(shape.shape);
        report.volume_before = std::abs(v_before);
        double v_ref = std::abs(v_before);

        const ShapeFixBudgetCpp budget = compute_shape_fix_budget_for_shape(shape.shape);
        const double min_solid_floor = std::min(1e-6, std::max(1e-12, v_ref * 1e-4));
        const ShapePreservationSnapshotCpp before_snap =
            capture_preservation_snapshot(shape.shape, min_solid_floor);
        const bool allow_sign_flip = !report.was_valid_before || (v_before < -1e-6);

        auto preservation_ok = [&](const TopoDS_Shape& cand) -> bool {
            if (cand.IsNull() || !has_any_solid(cand)) {
                return false;
            }
            const ShapePreservationSnapshotCpp cand_snap =
                capture_preservation_snapshot(cand, min_solid_floor);
            return check_shape_preservation(before_snap, cand_snap, budget.max_tol_mm, allow_sign_flip);
        };

        // 2. Deep copy + policy-bounded ShapeFix_Shape (never blanket 1e-2 or 1.0 mm!)
        BRepBuilderAPI_Copy copier(shape.shape, Standard_True);
        TopoDS_Shape work = (copier.IsDone() && !copier.Shape().IsNull()) ? copier.Shape() : shape.shape;
        {
            Handle(ShapeFix_Shape) sfs = new ShapeFix_Shape(work);
            apply_shape_fix_budget(sfs, budget);
            sfs->Perform();
            TopoDS_Shape res = sfs->Shape();
            if (!res.IsNull() && has_any_solid(res) && (v_ref <= 1e-6 || preservation_ok(res))) {
                work = res;
            }
        }

        // 3. Policy-bounded ShapeFix_Wireframe (FixWireGaps + FixSmallEdges without silent edge drops)
        {
            bool cur_valid = (BRepCheck_Analyzer(work).IsValid() == Standard_True);
            Handle(ShapeFix_Wireframe) sfw = new ShapeFix_Wireframe(work);
            apply_shape_fix_budget(sfw, budget);
            sfw->ModeDropSmallEdges() = Standard_False;
            sfw->FixWireGaps();
            sfw->FixSmallEdges();
            TopoDS_Shape wf_res = sfw->Shape();
            if (!wf_res.IsNull() && has_any_solid(wf_res) && preservation_ok(wf_res)) {
                bool wf_valid = (BRepCheck_Analyzer(wf_res).IsValid() == Standard_True);
                if (wf_valid || !cur_valid) {
                    work = wf_res;
                }
            }
        }

        // 4. Policy-bounded ShapeFix_FixSmallFace (guarded by full preservation gate)
        {
            Handle(ShapeFix_FixSmallFace) sff = new ShapeFix_FixSmallFace();
            sff->Init(work);
            apply_shape_fix_budget(sff, budget);
            sff->Perform();
            TopoDS_Shape sf_res = sff->Shape();
            if (!sf_res.IsNull() &&
                has_any_solid(sf_res) &&
                BRepCheck_Analyzer(sf_res).IsValid() &&
                preservation_ok(sf_res)) {
                work = sf_res;
            }
        }

        // 5. Guarded UnifySameDomain under the same policy budget
        work = unify_same_domain_guarded(work, v_ref > 1e-6 ? v_ref : -1.0, nullptr, &budget);

        // 6. Validate final solid and populate report
        std::unique_ptr<ShapeHandle> finalized = finalize_solid(work, "DeepHeal");
        report.after_faces = count_subshapes(finalized->shape, TopAbs_FACE);
        report.after_edges = count_subshapes(finalized->shape, TopAbs_EDGE);
        report.is_valid_after = (BRepCheck_Analyzer(finalized->shape).IsValid() == Standard_True);
        report.volume_after = std::abs(shape_volume(finalized->shape));
        report.error = rust::String("");
        return finalized;
    } catch (const Standard_Failure& ex) {
        std::string msg = std::string("OCCT DeepHeal error: ") + occt_err_msg(ex);
        report.error = rust::String::lossy(msg);
        throw std::runtime_error("E_OPERATION_FAILED|" + msg);
    } catch (const std::exception& ex) {
        report.error = rust::String::lossy(ex.what());
        throw;
    } catch (...) {
        report.error = rust::String("Unknown C++ exception in DeepHeal");
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in DeepHeal");
    }
}

std::unique_ptr<ShapeHandle> delete_faces_shape(
    const ShapeHandle& shape,
    rust::Slice<const uint32_t> face_ids) {
    OcctScopedLock lock(g_occt_kernel_mutex, "DeleteFaces");
    if (shape.shape.IsNull()) {
        throw std::runtime_error("E_NULL_SHAPE|DeleteFaces: Quellgeometrie ist leer");
    }
    if (face_ids.empty()) {
        throw std::runtime_error("E_INVALID_INPUT|DeleteFaces requires at least one face ID");
    }
    try {
        TopTools_IndexedMapOfShape face_map;
        TopExp::MapShapes(shape.shape, TopAbs_FACE, face_map);
        const uint32_t n_faces = safe_map_extent(face_map);
        if (n_faces == 0) {
            throw std::runtime_error("E_INVALID_INPUT|DeleteFaces: shape has no faces");
        }

        std::vector<uint32_t> unique_ids;
        unique_ids.reserve(face_ids.size());
        for (uint32_t fid : face_ids) {
            if (fid < 1 || fid > n_faces) {
                throw std::runtime_error(
                    "E_INVALID_INPUT|DeleteFaces: face_id " + std::to_string(fid) +
                    " out of bounds (1..=" + std::to_string(n_faces) + ")");
            }
            if (std::find(unique_ids.begin(), unique_ids.end(), fid) == unique_ids.end()) {
                unique_ids.push_back(fid);
            }
        }

        BRepAlgoAPI_Defeaturing df;
        df.SetShape(shape.shape);
        for (uint32_t fid : unique_ids) {
            df.AddFaceToRemove(face_map(static_cast<int>(fid)));
        }
        df.SetRunParallel(Standard_True);
        df.SetToFillHistory(Standard_True);
        df.Build();
        if (!df.IsDone() || df.HasErrors() || df.Shape().IsNull()) {
            throw std::runtime_error(
                "E_OPERATION_FAILED|DeleteFaces (BRepAlgoAPI_Defeaturing) could not close selected face(s)");
        }

        return finalize_boolean_result(
            df.Shape(), "DeleteFaces", &shape.shape, nullptr, df.History());
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(std::string("E_OPERATION_FAILED|OCCT DeleteFaces error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in delete_faces_shape");
    }
}

static TopoDS_Shape build_axial_annular_solid(
    const gp_Pnt& axis_loc,
    const gp_Dir& axis_dir,
    const gp_Dir& ref_x_dir,
    const gp_Dir& ref_y_dir,
    double r_inner,
    double r_outer,
    double z_min,
    double z_max,
    double u_min,
    double u_max) {
    gp_Vec z_vec(axis_dir);
    gp_Vec x_vec(ref_x_dir);
    gp_Vec y_vec(ref_y_dir);
    if (y_vec.Magnitude() < 1e-9) {
        y_vec = z_vec.Crossed(x_vec);
    }
    y_vec.Normalize();

    // Respect left-handed (mirrored) gp_Ax3 frames: u runs from XDir toward YDir,
    // so right-handed revolution around (X x Y) sweeps strictly in +u direction.
    gp_Vec revol_vec = x_vec.Crossed(y_vec);
    if (revol_vec.Magnitude() < 1e-9) {
        revol_vec = z_vec;
    }
    gp_Dir revol_dir(revol_vec);

    double u_span = u_max - u_min;
    bool full_rev = (!std::isfinite(u_span) || u_span >= 2.0 * M_PI - 1e-3);
    double u_start = full_rev ? 0.0 : u_min;
    double rev_angle = full_rev ? (2.0 * M_PI) : std::clamp(u_span, 1e-3, 2.0 * M_PI);

    gp_Vec start_rad = x_vec * std::cos(u_start) + y_vec * std::sin(u_start);
    start_rad.Normalize();

    auto make_rz_pt = [&](double r, double z) -> gp_Pnt {
        return gp_Pnt(
            axis_loc.X() + r * start_rad.X() + z * z_vec.X(),
            axis_loc.Y() + r * start_rad.Y() + z * z_vec.Y(),
            axis_loc.Z() + r * start_rad.Z() + z * z_vec.Z());
    };

    BRepBuilderAPI_MakePolygon poly;
    poly.Add(make_rz_pt(r_inner, z_min));
    poly.Add(make_rz_pt(r_outer, z_min));
    poly.Add(make_rz_pt(r_outer, z_max));
    poly.Add(make_rz_pt(r_inner, z_max));
    poly.Close();
    if (!poly.IsDone()) {
        throw std::runtime_error("E_OPERATION_FAILED|move_face annular profile polygon failed");
    }
    BRepBuilderAPI_MakeFace mk_face(poly.Wire(), Standard_True);
    if (!mk_face.IsDone()) {
        throw std::runtime_error("E_OPERATION_FAILED|move_face annular profile face failed");
    }
    gp_Ax1 axis(axis_loc, revol_dir);
    BRepPrimAPI_MakeRevol revol(mk_face.Face(), axis, rev_angle, Standard_True);
    revol.Build();
    if (!revol.IsDone() || revol.Shape().IsNull()) {
        throw std::runtime_error("E_OPERATION_FAILED|move_face annular revolve failed");
    }
    TopoDS_Shape s = revol.Shape();
    if (shape_volume(s) < 0.0) {
        s.Reverse();
    }
    return s;
}

static std::unique_ptr<ShapeHandle> thicken_curved_face_one_side(
    const TopoDS_Face& target_face,
    double offset_mm);
static bool offset_single_face_shape(
    const TopoDS_Face& target_face,
    double offset_mm,
    TopoDS_Face& out_face);
static TopoDS_Shape promote_shell_to_solid_if_needed(const TopoDS_Shape& in);
static TopoDS_Shape assemble_solids_with_cavities(
    const std::vector<TopoDS_Shell>& shells,
    int* out_outer_solid_count = nullptr);

std::unique_ptr<ShapeHandle> move_face_shape(
    const ShapeHandle& shape,
    uint32_t face_id,
    double offset_mm) {
    OcctScopedLock lock(g_occt_kernel_mutex, "MoveFace");
    if (shape.shape.IsNull()) {
        throw std::runtime_error("E_NULL_SHAPE|MoveFace: Quellgeometrie ist leer");
    }
    if (!std::isfinite(offset_mm) || std::abs(offset_mm) < 1e-4 || std::abs(offset_mm) > 1e5) {
        throw std::runtime_error(
            "E_INVALID_INPUT|MoveFace offset_mm must be finite with 1e-4 <= |offset_mm| <= 1e5");
    }
    try {
        TopTools_IndexedMapOfShape face_map;
        TopExp::MapShapes(shape.shape, TopAbs_FACE, face_map);
        const uint32_t n_faces = safe_map_extent(face_map);
        if (face_id < 1 || face_id > n_faces) {
            throw std::runtime_error(
                "E_INVALID_INPUT|MoveFace: face_id " + std::to_string(face_id) +
                " out of bounds (1..=" + std::to_string(n_faces) + ")");
        }
        const TopoDS_Face& face = TopoDS::Face(face_map(static_cast<int>(face_id)));
        BRepAdaptor_Surface surf(face, Standard_True);

        if (surf.GetType() == GeomAbs_Plane) {
            gp_Dir n = planar_face_outward_normal(face, surf);
            gp_Vec nvec(n);
            double d = std::abs(offset_mm);
            double eps = std::min(1e-3, d * 0.25);

            // Copy face with normalized forward/preserved topology before translating
            BRepBuilderAPI_Copy fcopy(face, Standard_True);
            TopoDS_Face base_face = (fcopy.IsDone() && !fcopy.Shape().IsNull())
                ? TopoDS::Face(fcopy.Shape())
                : face;

            gp_Trsf shift_trsf;
            gp_Vec sweep_vec;
            if (offset_mm > 0.0) {
                // Push outward: start slightly inward (-eps) to avoid coplanar ambiguity, sweep +(d + eps)
                shift_trsf.SetTranslation(-nvec * eps);
                sweep_vec = nvec * (d + eps);
            } else {
                // Pull inward: start slightly outside (+eps), sweep -(d + eps) inward to cut cleanly
                shift_trsf.SetTranslation(nvec * eps);
                sweep_vec = -nvec * (d + eps);
            }
            BRepBuilderAPI_Transform xf(base_face, shift_trsf, Standard_True);
            if (!xf.IsDone() || xf.Shape().IsNull()) {
                throw std::runtime_error("E_OPERATION_FAILED|MoveFace planar shift transform failed");
            }
            BRepPrimAPI_MakePrism prism(xf.Shape(), sweep_vec, Standard_True);
            prism.Build();
            if (!prism.IsDone() || prism.Shape().IsNull()) {
                throw std::runtime_error("E_OPERATION_FAILED|MoveFace planar MakePrism failed");
            }
            TopoDS_Shape prism_solid = prism.Shape();
            if (shape_volume(prism_solid) < 0.0) {
                prism_solid.Reverse();
            }

            auto res = (offset_mm > 0.0)
                ? run_boolean_with_healing<BRepAlgoAPI_Fuse>(shape.shape, prism_solid, "MoveFacePlanarPush")
                : run_boolean_with_healing<BRepAlgoAPI_Cut>(shape.shape, prism_solid, "MoveFacePlanarPull");
            remap_shifted_face_history(*res, face_id, face);
            return res;
        } else if (surf.GetType() == GeomAbs_Cylinder) {
            gp_Cylinder cyl = surf.Cylinder();
            double r_old = cyl.Radius();
            gp_Pnt axis_loc = cyl.Location();
            gp_Dir axis_dir = cyl.Axis().Direction();
            gp_Dir x_dir = cyl.XAxis().Direction();
            gp_Dir y_dir = cyl.YAxis().Direction();
            gp_Vec ax_vec(axis_dir);

            double umin = 0.0, umax = 0.0, vmin = 0.0, vmax = 0.0;
            BRepTools::UVBounds(face, umin, umax, vmin, vmax);
            if (!std::isfinite(vmin) || !std::isfinite(vmax) || vmax - vmin < 1e-4) {
                throw std::runtime_error("E_OPERATION_FAILED|MoveFace cylindrical axial bounds are degenerate");
            }
            double umid = 0.5 * (umin + umax);
            double vmid = 0.5 * (vmin + vmax);
            gp_Pnt pt_mid;
            gp_Vec du, dv;
            surf.D1(umid, vmid, pt_mid, du, dv);
            gp_Vec n_surf = du.Crossed(dv);
            if (face.Orientation() == TopAbs_REVERSED) {
                n_surf.Reverse();
            }
            gp_Vec rel(axis_loc, pt_mid);
            gp_Vec radial = rel - ax_vec * rel.Dot(ax_vec);
            bool is_internal = (n_surf.Magnitude() > 1e-12 &&
                                radial.Magnitude() > 1e-12 &&
                                n_surf.Dot(radial) < 0.0);

            // Positive offset_mm moves the cylindrical face outward along its material normal:
            // - External cylinder: R_new = R + offset_mm (positive grows, negative shrinks)
            // - Internal hole:     R_new = R - offset_mm (positive shrinks hole/adds material, negative enlarges hole)
            double r_new = is_internal ? (r_old - offset_mm) : (r_old + offset_mm);
            if (!std::isfinite(r_new) || r_new <= 0.05) {
                throw std::runtime_error(
                    "E_INVALID_INPUT|MoveFace resulting cylindrical radius must be > 0.05 mm");
            }

            double z_min = vmin;
            double z_max = vmax;
            double height = z_max - z_min;

            // Verify whether `face` is an untrimmed axis-orthogonal [umin, umax] x [vmin, vmax]
            // cylinder/sector (single wire whose non-degenerate edges are strictly constant-V
            // circles/arcs at vmin/vmax and constant-U axial lines at umin/umax). If the cylinder
            // has slanted/mitered/stepped/cross-drilled trim curves, use local face offset or
            // trimmed-face thickening so mitered ends and cross-holes are never overwritten.
            bool is_axis_orthogonal_rect_uv = true;
            {
                int wire_count = 0;
                for (TopExp_Explorer wexp(face, TopAbs_WIRE); wexp.More(); wexp.Next()) {
                    ++wire_count;
                }
                if (wire_count != 1) {
                    is_axis_orthogonal_rect_uv = false;
                }
                int non_degen_edges = 0;
                for (TopExp_Explorer eexp(face, TopAbs_EDGE);
                     eexp.More() && is_axis_orthogonal_rect_uv;
                     eexp.Next()) {
                    const TopoDS_Edge& e = TopoDS::Edge(eexp.Current());
                    if (BRep_Tool::Degenerated(e)) {
                        continue;
                    }
                    double cf = 0.0, cl = 0.0;
                    Handle(Geom2d_Curve) c2d = BRep_Tool::CurveOnSurface(e, face, cf, cl);
                    if (c2d.IsNull() || !std::isfinite(cf) || !std::isfinite(cl) || cl <= cf) {
                        is_axis_orthogonal_rect_uv = false;
                        break;
                    }
                    ++non_degen_edges;
                    double u_lo = std::numeric_limits<double>::infinity();
                    double u_hi = -std::numeric_limits<double>::infinity();
                    double v_lo = std::numeric_limits<double>::infinity();
                    double v_hi = -std::numeric_limits<double>::infinity();
                    constexpr int kSamples = 8;
                    for (int s = 0; s <= kSamples; ++s) {
                        double t = cf + (cl - cf) * (static_cast<double>(s) / kSamples);
                        gp_Pnt2d uv = c2d->Value(t);
                        u_lo = std::min(u_lo, uv.X());
                        u_hi = std::max(u_hi, uv.X());
                        v_lo = std::min(v_lo, uv.Y());
                        v_hi = std::max(v_hi, uv.Y());
                    }
                    const double v_tol = std::max(1e-3, height * 1e-5);
                    const bool is_const_v =
                        (v_hi - v_lo) <= v_tol &&
                        (std::abs(v_lo - vmin) <= v_tol || std::abs(v_hi - vmax) <= v_tol);
                    const bool near_u_bound =
                        std::abs(u_lo - umin) <= 1e-3 ||
                        std::abs(u_hi - umax) <= 1e-3 ||
                        std::abs(std::abs(u_lo - umin) - 2.0 * M_PI) <= 1e-3 ||
                        std::abs(std::abs(u_hi - umax) - 2.0 * M_PI) <= 1e-3;
                    const bool is_const_u = (u_hi - u_lo) <= 1e-4 && near_u_bound;
                    if (!is_const_v && !is_const_u) {
                        is_axis_orthogonal_rect_uv = false;
                        break;
                    }
                }
                if (non_degen_edges == 0) {
                    is_axis_orthogonal_rect_uv = false;
                }
                if (is_axis_orthogonal_rect_uv) {
                    try {
                        BRepTopAdaptor_FClass2d fcls(face, Precision::PConfusion());
                        const double du_span = umax - umin;
                        const double dv_span = vmax - vmin;
                        const double test_uvs[5][2] = {
                            {umid, vmid},
                            {umin + 0.05 * du_span, vmin + 0.05 * dv_span},
                            {umax - 0.05 * du_span, vmin + 0.05 * dv_span},
                            {umin + 0.05 * du_span, vmax - 0.05 * dv_span},
                            {umax - 0.05 * du_span, vmax - 0.05 * dv_span},
                        };
                        for (const auto& uv : test_uvs) {
                            if (fcls.Perform(gp_Pnt2d(uv[0], uv[1]), Standard_True) != TopAbs_IN) {
                                is_axis_orthogonal_rect_uv = false;
                                break;
                            }
                        }
                    } catch (const Standard_Failure&) {
                        is_axis_orthogonal_rect_uv = false;
                    }
                }
            }

            if (!is_axis_orthogonal_rect_uv) {
                const double v_before = std::abs(shape_volume(shape.shape));
                // Primary trimmed-cylinder strategy: local B-Rep single-face offset
                // (Offset = 0 everywhere except `face`, analytical neighbor intersection/extension).
                const GeomAbs_JoinType join_modes[2] = {GeomAbs_Intersection, GeomAbs_Arc};
                for (int attempt = 0; attempt < 2; ++attempt) {
                    try {
                        BRepOffset_MakeOffset mk;
                        mk.Initialize(
                            shape.shape,
                            0.0,
                            1e-3,
                            BRepOffset_Skin,
                            Standard_False,
                            Standard_False,
                            join_modes[attempt],
                            Standard_False,
                            Standard_True);
                        mk.SetOffsetOnFace(face, offset_mm);
                        mk.MakeOffsetShape();
                        if (!mk.IsDone() || mk.Shape().IsNull()) {
                            continue;
                        }
                        TopoDS_Shape raw_off = mk.Shape();
                        if (!has_any_solid(raw_off)) {
                            std::vector<TopoDS_Shell> shells;
                            for (TopExp_Explorer sexp(raw_off, TopAbs_SHELL); sexp.More(); sexp.Next()) {
                                shells.push_back(TopoDS::Shell(sexp.Current()));
                            }
                            if (shells.size() > 1) {
                                int sc = 0;
                                TopoDS_Shape assembled = assemble_solids_with_cavities(shells, &sc);
                                if (sc >= 1 && !assembled.IsNull()) {
                                    raw_off = assembled;
                                }
                            } else {
                                raw_off = promote_shell_to_solid_if_needed(raw_off);
                            }
                        }
                        Handle(BRepTools_History) pre_fix_hist;
                        if (!BRepCheck_Analyzer(raw_off).IsValid()) {
                            const ShapeFixBudgetCpp off_budget =
                                compute_shape_fix_budget_for_shape(raw_off);
                            Handle(ShapeFix_Shape) sfs = new ShapeFix_Shape(raw_off);
                            apply_shape_fix_budget(sfs, off_budget);
                            sfs->Perform();
                            if (!sfs->Shape().IsNull()) {
                                raw_off = sfs->Shape();
                                if (!sfs->Context().IsNull()) {
                                    pre_fix_hist = sfs->Context()->History();
                                }
                            }
                        }
                        if (!has_any_solid(raw_off)) {
                            raw_off = promote_shell_to_solid_if_needed(raw_off);
                        }
                        Handle(BRepTools_History) fin_fix_hist;
                        auto res = finalize_solid(raw_off, "MoveFaceCylOffset", &fin_fix_hist);
                        const double v_after = std::abs(shape_volume(res->shape));
                        const bool vol_ok = (offset_mm > 0.0)
                            ? (v_after > v_before + 1e-4)
                            : (v_after < v_before - 1e-4);
                        if (!vol_ok) {
                            continue;
                        }
                        Handle(BRepTools_History) fix_hist = pre_fix_hist;
                        if (!fin_fix_hist.IsNull()) {
                            if (fix_hist.IsNull()) {
                                fix_hist = fin_fix_hist;
                            } else {
                                Handle(BRepTools_History) merged = new BRepTools_History();
                                merged->Merge(fix_hist);
                                merged->Merge(fin_fix_hist);
                                fix_hist = merged;
                            }
                        }
                        TopTools_IndexedMapOfShape out_faces;
                        TopExp::MapShapes(res->shape, TopAbs_FACE, out_faces);
                        for (int fi = 1; fi <= face_map.Extent(); ++fi) {
                            const TopoDS_Shape& f_in = face_map(fi);
                            if (mk.IsDeleted(f_in)) {
                                res->deleted_a_faces.push_back(static_cast<uint32_t>(fi));
                                continue;
                            }
                            const TopTools_ListOfShape& mods = mk.Modified(f_in);
                            if (!mods.IsEmpty()) {
                                uint32_t split_idx = 0;
                                for (TopTools_ListOfShape::Iterator it(mods); it.More(); it.Next()) {
                                    std::vector<uint32_t> fids;
                                    collect_resolved_face_ids(it.Value(), out_faces, fix_hist, fids);
                                    for (uint32_t oid : fids) {
                                        res->face_history.push_back(
                                            {oid, 7, static_cast<uint32_t>(fi), split_idx++});
                                    }
                                }
                            } else {
                                std::vector<uint32_t> fids;
                                collect_resolved_face_ids(f_in, out_faces, fix_hist, fids);
                                uint32_t split_idx = 0;
                                for (uint32_t oid : fids) {
                                    res->face_history.push_back(
                                        {oid, 7, static_cast<uint32_t>(fi), split_idx++});
                                }
                            }
                            const TopTools_ListOfShape& gens = mk.Generated(f_in);
                            uint32_t g_split = 0;
                            for (TopTools_ListOfShape::Iterator it(gens); it.More(); it.Next()) {
                                std::vector<uint32_t> fids;
                                collect_resolved_face_ids(it.Value(), out_faces, fix_hist, fids);
                                for (uint32_t oid : fids) {
                                    res->face_history.push_back(
                                        {oid, 6, static_cast<uint32_t>(fi), g_split++});
                                }
                            }
                        }
                        return res;
                    } catch (const Standard_Failure&) {
                    } catch (const std::exception&) {
                    }
                }

                // Fallback trimmed-cylinder strategy: thicken a clean copy of the actual trimmed
                // cylindrical face along the signed direction toward `r_new` and Fuse / Cut,
                // verifying volume moves in the expected direction.
                BRepBuilderAPI_Copy fcopy(face, Standard_True);
                TopoDS_Face base_face = (fcopy.IsDone() && !fcopy.Shape().IsNull())
                    ? TopoDS::Face(fcopy.Shape())
                    : face;
                const double d_abs = std::abs(offset_mm);
                const double eps_rad =
                    std::min(1e-2, std::min(d_abs * 0.25, std::min(r_old, r_new) * 0.1));
                auto slab_matches_target_radius = [&](const TopoDS_Shape& slab) -> bool {
                    bool want_larger = (r_new > r_old);
                    for (TopExp_Explorer vexp(slab, TopAbs_VERTEX); vexp.More(); vexp.Next()) {
                        gp_Pnt vp = BRep_Tool::Pnt(TopoDS::Vertex(vexp.Current()));
                        gp_Vec rel_v(axis_loc, vp);
                        gp_Vec rad_v = rel_v - ax_vec * rel_v.Dot(ax_vec);
                        double rv = rad_v.Magnitude();
                        if (want_larger && rv > r_old + 0.25 * d_abs) {
                            return true;
                        }
                        if (!want_larger && rv < r_old - 0.25 * d_abs) {
                            return true;
                        }
                    }
                    return false;
                };
                for (double sign : {1.0, -1.0}) {
                    try {
                        TopoDS_Face start_f = base_face;
                        double thk = sign * d_abs;
                        TopoDS_Face shifted;
                        if (offset_single_face_shape(base_face, -sign * eps_rad, shifted)) {
                            start_f = shifted;
                            thk = sign * (d_abs + eps_rad);
                        }
                        auto slab = thicken_curved_face_one_side(start_f, thk);
                        if (!slab_matches_target_radius(slab->shape)) {
                            continue;
                        }
                        auto cand = (offset_mm > 0.0)
                            ? run_boolean_with_healing<BRepAlgoAPI_Fuse>(
                                  shape.shape, slab->shape, "MoveFaceCylTrimmedPush")
                            : run_boolean_with_healing<BRepAlgoAPI_Cut>(
                                  shape.shape, slab->shape, "MoveFaceCylTrimmedPull");
                        const double v_after = std::abs(shape_volume(cand->shape));
                        const bool vol_ok = (offset_mm > 0.0)
                            ? (v_after > v_before + 1e-4)
                            : (v_after < v_before - 1e-4);
                        if (vol_ok) {
                            remap_shifted_face_history(*cand, face_id, face);
                            return cand;
                        }
                    } catch (const OcctCancelledError&) {
                        throw;
                    } catch (...) {
                    }
                }
                throw std::runtime_error(
                    "E_OPERATION_FAILED|MoveFace on trimmed cylindrical face could not offset cleanly");
            }

            if (offset_mm > 0.0) {
                // Adding material (FUSE): exact axial span [z_min, z_max] with tiny radial overlap into existing body
                double eps_rad = std::min(1e-2, std::min(r_old, r_new) * 0.2);
                double r_in = is_internal ? r_new : std::max(0.01, r_old - eps_rad);
                double r_out = is_internal ? (r_old + eps_rad) : r_new;
                TopoDS_Shape sleeve = build_axial_annular_solid(
                    axis_loc, axis_dir, x_dir, y_dir, r_in, r_out, z_min, z_max, umin, umax);
                auto res = run_boolean_with_healing<BRepAlgoAPI_Fuse>(shape.shape, sleeve, "MoveFaceCylPush");
                remap_shifted_face_history(*res, face_id, face);
                return res;
            } else {
                // Removing material (CUT): always cut an annular sleeve (never a full cylinder from 0..R_new)
                // so coaxial inner pins/bosses inside an expanded bore are never destroyed.
                // Try exact axial span first (preserves shoulders & blind holes), then fall back to tiny axial margin.
                auto build_cyl_cutter = [&](double z_margin) -> TopoDS_Shape {
                    double za = z_min - z_margin;
                    double zb = z_max + z_margin;
                    double over_rad = is_internal
                        ? 0.0
                        : std::max(0.5, (r_old - r_new) * 0.5);
                    double eps_in = is_internal ? std::min(1e-2, r_old * 0.05) : 0.0;
                    double r_in = is_internal ? std::max(0.01, r_old - eps_in) : r_new;
                    double r_out = is_internal ? r_new : (r_old + over_rad);
                    return build_axial_annular_solid(
                        axis_loc, axis_dir, x_dir, y_dir, r_in, r_out, za, zb, umin, umax);
                };

                try {
                    TopoDS_Shape cutter_exact = build_cyl_cutter(0.0);
                    auto res = run_boolean_with_healing<BRepAlgoAPI_Cut>(shape.shape, cutter_exact, "MoveFaceCylPull");
                    remap_shifted_face_history(*res, face_id, face);
                    return res;
                } catch (const OcctCancelledError&) {
                    throw;
                } catch (const std::exception&) {
                    double eps_z = std::min(1e-3, height * 0.1);
                    TopoDS_Shape cutter_marg = build_cyl_cutter(eps_z);
                    auto res = run_boolean_with_healing<BRepAlgoAPI_Cut>(shape.shape, cutter_marg, "MoveFaceCylPull");
                    remap_shifted_face_history(*res, face_id, face);
                    return res;
                }
            }
        } else {
            throw std::runtime_error("E_INVALID_INPUT|move_face supports planar and cylindrical faces");
        }
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(std::string("E_OPERATION_FAILED|OCCT MoveFace error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in move_face_shape");
    }
}

std::unique_ptr<ShapeHandle> split_face_shape(
    const ShapeHandle& shape,
    uint32_t face_id,
    double ox, double oy, double oz,
    double ux, double uy, double uz,
    double vx, double vy, double vz,
    double nx, double ny, double nz) {
    OcctScopedLock lock(g_occt_kernel_mutex, "SplitFace");
    if (shape.shape.IsNull()) {
        throw std::runtime_error("E_NULL_SHAPE|SplitFace: Quellgeometrie ist leer");
    }
    if (!is_valid_coord(ox) || !is_valid_coord(oy) || !is_valid_coord(oz) ||
        !is_valid_dir(ux, uy, uz) || !is_valid_dir(vx, vy, vz) || !is_valid_dir(nx, ny, nz)) {
        throw std::runtime_error("E_INVALID_INPUT|SplitFace plane frame is invalid");
    }
    try {
        TopTools_IndexedMapOfShape face_map;
        TopExp::MapShapes(shape.shape, TopAbs_FACE, face_map);
        const uint32_t n_faces = safe_map_extent(face_map);
        if (face_id < 1 || face_id > n_faces) {
            throw std::runtime_error(
                "E_INVALID_INPUT|SplitFace: face_id " + std::to_string(face_id) +
                " out of bounds (1..=" + std::to_string(n_faces) + ")");
        }
        const TopoDS_Face& target_face = TopoDS::Face(face_map(static_cast<int>(face_id)));

        Bnd_Box sbox;
        BRepBndLib::Add(shape.shape, sbox);
        double diag = 100.0;
        if (!sbox.IsVoid()) {
            double xmin, ymin, zmin, xmax, ymax, zmax;
            sbox.Get(xmin, ymin, zmin, xmax, ymax, zmax);
            double d = std::sqrt(
                (xmax - xmin) * (xmax - xmin) +
                (ymax - ymin) * (ymax - ymin) +
                (zmax - zmin) * (zmax - zmin));
            if (std::isfinite(d) && d > 0.0) {
                diag = d;
            }
        }
        double half_extent = std::max(200.0, 3.0 * diag);

        gp_Pnt origin(ox, oy, oz);
        gp_Dir n_dir(nx, ny, nz);
        gp_Vec n_vec(n_dir);
        gp_Vec u_vec(ux, uy, uz);
        u_vec = u_vec - n_vec * u_vec.Dot(n_vec);
        if (u_vec.Magnitude() < 1e-6) {
            gp_Vec ref_v = std::abs(n_dir.X()) < 0.85 ? gp_Vec(1.0, 0.0, 0.0) : gp_Vec(0.0, 1.0, 0.0);
            u_vec = ref_v - n_vec * ref_v.Dot(n_vec);
        }
        u_vec.Normalize();
        gp_Pln split_pln(gp_Ax3(origin, n_dir, gp_Dir(u_vec)));
        TopoDS_Face split_face_tool = BRepBuilderAPI_MakeFace(
            split_pln, -half_extent, half_extent, -half_extent, half_extent).Face();

        // Compute the exact 1D intersection curve(s) lying on the selected target face
        BRepAlgoAPI_Section sec(target_face, split_face_tool, Standard_False);
        sec.SetNonDestructive(Standard_True);
        sec.ComputePCurveOn1(Standard_True);
        sec.Approximation(Standard_True);
        sec.Build();
        if (!sec.IsDone() || sec.Shape().IsNull()) {
            throw std::runtime_error("E_OPERATION_FAILED|SplitFace section intersection failed");
        }

        BRep_Builder builder;
        TopoDS_Compound sec_edges;
        builder.MakeCompound(sec_edges);
        int n_sec_edges = 0;
        for (TopExp_Explorer exp(sec.Shape(), TopAbs_EDGE); exp.More(); exp.Next()) {
            const TopoDS_Edge& e = TopoDS::Edge(exp.Current());
            if (!BRep_Tool::Degenerated(e)) {
                builder.Add(sec_edges, e);
                ++n_sec_edges;
            }
        }
        if (n_sec_edges == 0) {
            throw std::runtime_error("E_INVALID_INPUT|SplitFace: plane does not intersect the selected face");
        }

        uint32_t before_faces = static_cast<uint32_t>(n_faces);
        uint32_t before_solids = count_subshapes(shape.shape, TopAbs_SOLID);
        double v_before = std::abs(shape_volume(shape.shape));

        auto validate_split_result = [&](const TopoDS_Shape& cand) -> bool {
            if (cand.IsNull()) return false;
            if (!BRepCheck_Analyzer(cand).IsValid()) return false;
            uint32_t af = count_subshapes(cand, TopAbs_FACE);
            uint32_t as = count_subshapes(cand, TopAbs_SOLID);
            double va = std::abs(shape_volume(cand));
            return af > before_faces &&
                   as == before_solids &&
                   va > 1e-6 &&
                   (v_before <= 1e-6 || std::abs(va - v_before) / v_before < 1e-3);
        };

        // Strategy 1: Split the solid directly with the 1D section edge(s) on target_face.
        // Because the tool is 1D, BOPAlgo_Splitter keeps the 3D solid intact while splitting
        // target_face AND inserting shared split vertices on adjacent face edges (zero T-junctions).
        {
            BOPAlgo_Splitter splitter;
            splitter.AddArgument(shape.shape);
            splitter.AddTool(sec_edges);
            splitter.SetNonDestructive(Standard_True);
            splitter.SetRunParallel(Standard_True);
            splitter.SetToFillHistory(Standard_True);
            splitter.SetFuzzyValue(1e-5);
            splitter.Perform();
            if (!splitter.HasErrors() && !splitter.Shape().IsNull()) {
                TopoDS_Shape cand = splitter.Shape();
                if (validate_split_result(cand)) {
                    Handle(BRepTools_History) fin_hist;
                    auto res = finalize_solid(cand, "SplitFace", &fin_hist);
                    Handle(BRepTools_History) combined = splitter.History();
                    if (!fin_hist.IsNull()) {
                        Handle(BRepTools_History) merged = new BRepTools_History();
                        if (!combined.IsNull()) {
                            merged->Merge(combined);
                        }
                        merged->Merge(fin_hist);
                        combined = merged;
                    }
                    attach_brep_tools_history(*res, shape.shape, TopoDS_Shape(), combined);
                    return res;
                }
            }
        }

        // Strategy 2: Split the shell(s) of the solid with the 1D section edge(s) and rebuild solid(s).
        {
            TopoDS_Compound shells_comp;
            builder.MakeCompound(shells_comp);
            for (TopExp_Explorer sexp(shape.shape, TopAbs_SHELL); sexp.More(); sexp.Next()) {
                builder.Add(shells_comp, sexp.Current());
            }
            BOPAlgo_Splitter shell_splitter;
            shell_splitter.AddArgument(shells_comp);
            shell_splitter.AddTool(sec_edges);
            shell_splitter.SetNonDestructive(Standard_True);
            shell_splitter.SetRunParallel(Standard_True);
            shell_splitter.SetToFillHistory(Standard_True);
            shell_splitter.SetFuzzyValue(1e-5);
            shell_splitter.Perform();
            if (!shell_splitter.HasErrors() && !shell_splitter.Shape().IsNull()) {
                TopoDS_Compound rebuilt_solids;
                builder.MakeCompound(rebuilt_solids);
                int built_count = 0;
                TopoDS_Shape last_solid;
                for (TopExp_Explorer shexp(shell_splitter.Shape(), TopAbs_SHELL); shexp.More(); shexp.Next()) {
                    BRepBuilderAPI_MakeSolid mk_sol(TopoDS::Shell(shexp.Current()));
                    if (mk_sol.IsDone()) {
                        TopoDS_Shape sol = mk_sol.Solid();
                        if (shape_volume(sol) < 0.0) {
                            sol.Reverse();
                        }
                        builder.Add(rebuilt_solids, sol);
                        last_solid = sol;
                        ++built_count;
                    }
                }
                TopoDS_Shape cand = (built_count == 1) ? last_solid : TopoDS_Shape(rebuilt_solids);
                if (built_count > 0 && validate_split_result(cand)) {
                    Handle(BRepTools_History) fin_hist;
                    auto res = finalize_solid(cand, "SplitFace", &fin_hist);
                    Handle(BRepTools_History) combined = shell_splitter.History();
                    if (!fin_hist.IsNull()) {
                        Handle(BRepTools_History) merged = new BRepTools_History();
                        if (!combined.IsNull()) {
                            merged->Merge(combined);
                        }
                        merged->Merge(fin_hist);
                        combined = merged;
                    }
                    attach_brep_tools_history(*res, shape.shape, TopoDS_Shape(), combined);
                    return res;
                }
            }
        }

        // Strategy 3: Split target_face alone with split_face_tool and substitute via BRepTools_ReShape + ShapeFix_Shape.
        {
            BOPAlgo_Splitter face_splitter;
            face_splitter.AddArgument(target_face);
            face_splitter.AddTool(split_face_tool);
            face_splitter.SetNonDestructive(Standard_True);
            face_splitter.SetRunParallel(Standard_True);
            face_splitter.SetToFillHistory(Standard_True);
            face_splitter.SetFuzzyValue(1e-5);
            face_splitter.Perform();
            if (!face_splitter.HasErrors() && !face_splitter.Shape().IsNull()) {
                Handle(BRepTools_ReShape) reshape = new BRepTools_ReShape();
                reshape->Replace(target_face, face_splitter.Shape());
                TopoDS_Shape reshaped = reshape->Apply(shape.shape);
                if (!reshaped.IsNull()) {
                    const ShapeFixBudgetCpp split_budget =
                        compute_shape_fix_budget_for_shape(reshaped);
                    Handle(ShapeFix_Shape) sfs = new ShapeFix_Shape(reshaped);
                    apply_shape_fix_budget(sfs, split_budget);
                    sfs->Perform();
                    TopoDS_Shape cand = (!sfs->Shape().IsNull()) ? sfs->Shape() : reshaped;
                    if (validate_split_result(cand)) {
                        Handle(BRepTools_History) fin_hist;
                        auto res = finalize_solid(cand, "SplitFace", &fin_hist);
                        Handle(BRepTools_History) post_reshape_hist;
                        if (!sfs->Shape().IsNull() && !sfs->Context().IsNull()) {
                            post_reshape_hist = sfs->Context()->History();
                        }
                        if (!fin_hist.IsNull()) {
                            if (post_reshape_hist.IsNull()) {
                                post_reshape_hist = fin_hist;
                            } else {
                                Handle(BRepTools_History) merged = new BRepTools_History();
                                merged->Merge(post_reshape_hist);
                                merged->Merge(fin_hist);
                                post_reshape_hist = merged;
                            }
                        }
                        TopTools_IndexedMapOfShape out_faces;
                        TopExp::MapShapes(res->shape, TopAbs_FACE, out_faces);
                        std::vector<bool> claimed_out(static_cast<size_t>(out_faces.Extent()) + 1, false);
                        for (int fi = 1; fi <= face_map.Extent(); ++fi) {
                            TopoDS_Shape post_rs = reshape->Value(face_map(fi));
                            if (post_rs.IsNull()) {
                                res->deleted_a_faces.push_back(static_cast<uint32_t>(fi));
                                continue;
                            }
                            std::vector<uint32_t> fids;
                            collect_resolved_face_ids(post_rs, out_faces, post_reshape_hist, fids);
                            uint32_t split_idx = 0;
                            for (uint32_t oid : fids) {
                                if (oid >= 1 && oid < claimed_out.size() && !claimed_out[oid]) {
                                    claimed_out[oid] = true;
                                    res->face_history.push_back(
                                        {oid, 7, static_cast<uint32_t>(fi), split_idx++});
                                }
                            }
                        }
                        return res;
                    }
                }
            }
        }

        throw std::runtime_error(
            "E_OPERATION_FAILED|SplitFace could not produce a valid watertight split solid");
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(std::string("E_OPERATION_FAILED|OCCT SplitFace error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in split_face_shape");
    }
}

std::unique_ptr<ShapeHandle> apply_fillet(
    const ShapeHandle& shape,
    rust::Slice<const uint32_t> edge_ids,
    double radius) {
    OcctScopedLock lock(g_occt_kernel_mutex, "Fillet");
    if (shape.shape.IsNull()) {
        throw std::runtime_error("E_NULL_SHAPE|Fillet: Quellgeometrie ist leer");
    }
    if (!is_valid_pos(radius, 1e-5)) {
        throw std::runtime_error("E_INVALID_INPUT|Fillet radius must be finite and > 0");
    }
    try {
        TopTools_IndexedMapOfShape edge_map;
        TopExp::MapShapes(shape.shape, TopAbs_EDGE, edge_map);
        if (edge_map.IsEmpty()) {
            throw std::runtime_error("E_INVALID_INPUT|No edges available for fillet");
        }
        TopTools_IndexedDataMapOfShapeListOfShape edge_faces;
        TopExp::MapShapesAndAncestors(shape.shape, TopAbs_EDGE, TopAbs_FACE, edge_faces);

        auto is_sharp_edge = [&](const TopoDS_Edge& edge) -> bool {
            if (BRep_Tool::Degenerated(edge)) return false;
            if (!edge_faces.Contains(edge)) return false;
            const TopTools_ListOfShape& flist = edge_faces.FindFromKey(edge);
            if (flist.Extent() < 2) return false;
            const TopoDS_Face& f1 = TopoDS::Face(flist.First());
            const TopoDS_Face& f2 = TopoDS::Face(flist.Last());
            if (f1.IsSame(f2)) return false; // skip cylindrical/periodic seam edges
            return true;
        };

        BRepFilletAPI_MakeFillet mk(shape.shape);
        int added = 0;
        const uint32_t n_edges = safe_map_extent(edge_map);
        if (edge_ids.empty()) {
            for (int i = 1; i <= edge_map.Extent(); ++i) {
                const TopoDS_Edge& edge = TopoDS::Edge(edge_map(i));
                if (is_sharp_edge(edge)) {
                    mk.Add(radius, edge);
                    added++;
                }
            }
        } else {
            std::vector<bool> seen(static_cast<size_t>(n_edges) + 1, false);
            for (uint32_t eid : edge_ids) {
                if (eid < 1 || eid > n_edges) {
                    throw std::runtime_error("E_INVALID_INPUT|Fillet edge_id out of range");
                }
                if (seen[eid]) {
                    continue;
                }
                seen[eid] = true;
                const TopoDS_Edge& edge = TopoDS::Edge(edge_map(static_cast<int>(eid)));
                if (is_sharp_edge(edge)) {
                    mk.Add(radius, edge);
                    added++;
                }
            }
        }

        if (added == 0) {
            throw std::runtime_error("E_INVALID_INPUT|No valid edges found for fillet");
        }
        occt_throw_if_cancelled("Fillet");
        Handle(Message_ProgressIndicator) prog;
        mk.Build(make_cancel_progress_range(prog));
        occt_throw_if_cancelled("Fillet");
        if (!mk.IsDone()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT Fillet could not be built (radius may be too large for selected edges)");
        }
        Handle(BRepTools_History) fix_hist;
        auto res = finalize_solid(mk.Shape(), "Fillet", &fix_hist);
        attach_fillet_chamfer_history(*res, shape.shape, mk, edge_map, 4, fix_hist);
        return res;
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(std::string("E_OPERATION_FAILED|OCCT Fillet error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in apply_fillet");
    }
}

std::unique_ptr<ShapeHandle> apply_variable_fillet(
    const ShapeHandle& shape,
    rust::Slice<const uint32_t> edge_ids,
    double radius_start,
    double radius_end) {
    OcctScopedLock lock(g_occt_kernel_mutex, "VariableFillet");
    if (shape.shape.IsNull()) {
        throw std::runtime_error("E_NULL_SHAPE|VariableFillet: Quellgeometrie ist leer");
    }
    if (!is_valid_pos(radius_start, 1e-5) || !is_valid_pos(radius_end, 1e-5)) {
        throw std::runtime_error("E_INVALID_INPUT|VariableFillet radii must be finite and > 0");
    }
    if (edge_ids.empty()) {
        throw std::runtime_error("E_INVALID_INPUT|VariableFillet requires at least one explicitly selected edge");
    }
    try {
        TopTools_IndexedMapOfShape edge_map;
        TopExp::MapShapes(shape.shape, TopAbs_EDGE, edge_map);
        if (edge_map.IsEmpty()) {
            throw std::runtime_error("E_INVALID_INPUT|No edges available for variable fillet");
        }
        TopTools_IndexedDataMapOfShapeListOfShape edge_faces;
        TopExp::MapShapesAndAncestors(shape.shape, TopAbs_EDGE, TopAbs_FACE, edge_faces);

        auto is_sharp_edge = [&](const TopoDS_Edge& edge) -> bool {
            if (BRep_Tool::Degenerated(edge)) return false;
            if (!edge_faces.Contains(edge)) return false;
            const TopTools_ListOfShape& flist = edge_faces.FindFromKey(edge);
            if (flist.Extent() < 2) return false;
            const TopoDS_Face& f1 = TopoDS::Face(flist.First());
            const TopoDS_Face& f2 = TopoDS::Face(flist.Last());
            return !f1.IsSame(f2);
        };

        BRepFilletAPI_MakeFillet mk(shape.shape);
        int added = 0;
        const uint32_t n_edges = safe_map_extent(edge_map);
        std::vector<bool> seen(static_cast<size_t>(n_edges) + 1, false);
        for (uint32_t eid : edge_ids) {
            if (eid < 1 || eid > n_edges) {
                throw std::runtime_error("E_INVALID_INPUT|VariableFillet edge_id out of range");
            }
            if (seen[eid]) {
                continue;
            }
            seen[eid] = true;
            const TopoDS_Edge& edge = TopoDS::Edge(edge_map(static_cast<int>(eid)));
            if (is_sharp_edge(edge)) {
                if (std::abs(radius_start - radius_end) < 1e-6) {
                    mk.Add(radius_start, edge);
                } else {
                    mk.Add(radius_start, radius_end, edge);
                }
                added++;
            }
        }
        if (added == 0) {
            throw std::runtime_error("E_INVALID_INPUT|No valid sharp edges found for variable fillet");
        }
        occt_throw_if_cancelled("VariableFillet");
        Handle(Message_ProgressIndicator) prog;
        mk.Build(make_cancel_progress_range(prog));
        occt_throw_if_cancelled("VariableFillet");
        if (!mk.IsDone()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT VariableFillet could not be built (radii may be too large for selected edges)");
        }
        Handle(BRepTools_History) fix_hist;
        auto res = finalize_solid(mk.Shape(), "VariableFillet", &fix_hist);
        attach_fillet_chamfer_history(*res, shape.shape, mk, edge_map, 4, fix_hist);
        return res;
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(std::string("E_OPERATION_FAILED|OCCT VariableFillet error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in apply_variable_fillet");
    }
}

std::unique_ptr<ShapeHandle> apply_chamfer(
    const ShapeHandle& shape,
    rust::Slice<const uint32_t> edge_ids,
    double distance) {
    OcctScopedLock lock(g_occt_kernel_mutex, "Chamfer");
    if (shape.shape.IsNull()) {
        throw std::runtime_error("E_NULL_SHAPE|Chamfer: Quellgeometrie ist leer");
    }
    if (!is_valid_pos(distance, 1e-5)) {
        throw std::runtime_error("E_INVALID_INPUT|Chamfer distance must be finite and > 0");
    }
    try {
        TopTools_IndexedMapOfShape edge_map;
        TopExp::MapShapes(shape.shape, TopAbs_EDGE, edge_map);
        TopTools_IndexedDataMapOfShapeListOfShape edge_faces;
        TopExp::MapShapesAndAncestors(shape.shape, TopAbs_EDGE, TopAbs_FACE, edge_faces);

        BRepFilletAPI_MakeChamfer mk(shape.shape);
        int added = 0;
        const uint32_t n_edges = safe_map_extent(edge_map);
        auto add_edge = [&](uint32_t eid) {
            if (eid < 1 || eid > n_edges) return;
            const TopoDS_Edge& edge = TopoDS::Edge(edge_map(static_cast<int>(eid)));
            if (BRep_Tool::Degenerated(edge)) return;
            if (edge_faces.Contains(edge)) {
                const TopTools_ListOfShape& faces = edge_faces.FindFromKey(edge);
                if (faces.Extent() >= 2 && !faces.First().IsSame(faces.Last())) {
                    mk.Add(distance, edge);
                    added++;
                }
            }
        };

        if (edge_ids.empty()) {
            for (uint32_t i = 1; i <= n_edges; ++i) {
                add_edge(i);
            }
        } else {
            std::vector<bool> seen(static_cast<size_t>(n_edges) + 1, false);
            for (uint32_t eid : edge_ids) {
                if (eid < 1 || eid > n_edges) {
                    throw std::runtime_error("E_INVALID_INPUT|Chamfer edge_id out of range");
                }
                if (seen[eid]) {
                    continue;
                }
                seen[eid] = true;
                add_edge(eid);
            }
        }

        if (added == 0) {
            throw std::runtime_error("E_INVALID_INPUT|No valid edges found for chamfer");
        }
        occt_throw_if_cancelled("Chamfer");
        Handle(Message_ProgressIndicator) prog;
        mk.Build(make_cancel_progress_range(prog));
        occt_throw_if_cancelled("Chamfer");
        if (!mk.IsDone()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT Chamfer could not be built (distance may be too large)");
        }
        Handle(BRepTools_History) fix_hist;
        auto res = finalize_solid(mk.Shape(), "Chamfer", &fix_hist);
        attach_fillet_chamfer_history(*res, shape.shape, mk, edge_map, 5, fix_hist);
        return res;
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(std::string("E_OPERATION_FAILED|OCCT Chamfer error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in apply_chamfer");
    }
}

static inline double compute_shell_offset_tol(double min_thickness_mm) {
    const double t = std::abs(min_thickness_mm);
    const double scaled = std::max(5e-6, t * 5e-4);
    return std::clamp(std::min(scaled, 0.02 * t), 1e-7, 2.5e-4);
}

// Captures GeomAbs_Arc join ShellOffset faces generated from concave interior edges and
// vertices of `in_shape` (plus deterministic ShellOffset fallback for any remaining internal
// arc-cap face omitted by OCCT's MakeOffset::Generated), mirroring attach_fillet_chamfer_history.
template <typename ShellOp>
static void attach_shell_join_edge_vertex_history(
    ShapeHandle& res,
    const TopoDS_Shape& in_shape,
    ShellOp& mk,
    uint32_t n_in_faces,
    const TopTools_IndexedMapOfShape& out_faces,
    const Handle(BRepTools_History)& fix_hist,
    std::vector<bool>& recorded) {
    TopTools_IndexedMapOfShape in_edges, in_verts;
    TopExp::MapShapes(in_shape, TopAbs_EDGE, in_edges);
    TopExp::MapShapes(in_shape, TopAbs_VERTEX, in_verts);

    const uint32_t edge_src_base = n_in_faces;
    for (int ei = 1; ei <= in_edges.Extent(); ++ei) {
        uint32_t e_split = 0;
        const TopTools_ListOfShape& egens = mk.Generated(in_edges(ei));
        for (TopTools_ListOfShape::Iterator it(egens); it.More(); it.Next()) {
            std::vector<uint32_t> fids;
            collect_resolved_face_ids(it.Value(), out_faces, fix_hist, fids);
            for (uint32_t oid : fids) {
                if (oid >= 1 && oid < recorded.size() && !recorded[oid]) {
                    recorded[oid] = true;
                    res.face_history.push_back(
                        {oid, 6, edge_src_base + static_cast<uint32_t>(ei), e_split++});
                }
            }
        }
    }

    const uint32_t vert_src_base = edge_src_base + safe_map_extent(in_edges);
    for (int vi = 1; vi <= in_verts.Extent(); ++vi) {
        uint32_t v_split = 0;
        const TopTools_ListOfShape& vgens = mk.Generated(in_verts(vi));
        for (TopTools_ListOfShape::Iterator it(vgens); it.More(); it.Next()) {
            std::vector<uint32_t> fids;
            collect_resolved_face_ids(it.Value(), out_faces, fix_hist, fids);
            for (uint32_t oid : fids) {
                if (oid >= 1 && oid < recorded.size() && !recorded[oid]) {
                    recorded[oid] = true;
                    res.face_history.push_back(
                        {oid, 6, vert_src_base + static_cast<uint32_t>(vi), v_split++});
                }
            }
        }
    }

    const uint32_t fallback_src_base = vert_src_base + safe_map_extent(in_verts);
    for (int oid = 1; oid <= out_faces.Extent(); ++oid) {
        const size_t idx = static_cast<size_t>(oid);
        if (idx < recorded.size() && !recorded[idx]) {
            recorded[idx] = true;
            res.face_history.push_back(
                {static_cast<uint32_t>(oid), 6, fallback_src_base + static_cast<uint32_t>(oid), 0});
        }
    }
}

std::unique_ptr<ShapeHandle> apply_shell(
    const ShapeHandle& shape,
    rust::Slice<const uint32_t> remove_face_ids,
    double thickness) {
    OcctScopedLock lock(g_occt_kernel_mutex, "Shell");
    if (shape.shape.IsNull()) {
        throw std::runtime_error("E_NULL_SHAPE|Shell: Quellgeometrie ist leer");
    }
    if (!is_valid_pos(thickness, 1e-4)) {
        throw std::runtime_error("E_INVALID_INPUT|Shell wall thickness must be finite and > 0");
    }
    if (remove_face_ids.empty()) {
        throw std::runtime_error("E_INVALID_INPUT|Shell requires at least one explicitly selected face to remove");
    }
    try {
        TopTools_IndexedMapOfShape face_map;
        TopExp::MapShapes(shape.shape, TopAbs_FACE, face_map);
        if (face_map.IsEmpty()) {
            throw std::runtime_error("E_INVALID_INPUT|No faces available for Shell");
        }

        TopTools_ListOfShape faces_to_remove;
        const uint32_t n_faces = safe_map_extent(face_map);
        std::vector<bool> seen(static_cast<size_t>(n_faces) + 1, false);
        for (uint32_t fid : remove_face_ids) {
            if (fid < 1 || fid > n_faces) {
                throw std::runtime_error("E_INVALID_INPUT|Shell remove face_id out of range");
            }
            if (seen[fid]) {
                continue;
            }
            seen[fid] = true;
            faces_to_remove.Append(face_map(static_cast<int>(fid)));
        }
        if (faces_to_remove.IsEmpty()) {
            throw std::runtime_error("E_INVALID_INPUT|No valid face IDs provided for Shell");
        }

        occt_throw_if_cancelled("Shell");
        const double v_before = std::abs(shape_volume(shape.shape));
        const double abs_t = std::abs(thickness);
        const double offset_tol = compute_shell_offset_tol(abs_t);
        Handle(Message_ProgressIndicator) prog;
        BRepOffsetAPI_MakeThickSolid mk;
        mk.MakeThickSolidByJoin(
            shape.shape,
            faces_to_remove,
            -abs_t,
            offset_tol,
            BRepOffset_Skin,
            Standard_False,
            Standard_False,
            GeomAbs_Arc,
            Standard_False,
            make_cancel_progress_range(prog));
        occt_throw_if_cancelled("Shell");
        if (!mk.IsDone()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT Shell (MakeThickSolid) failed — try smaller wall thickness");
        }
        Handle(BRepTools_History) fix_hist;
        auto res = finalize_solid(mk.Shape(), "Shell", &fix_hist);
        const double v_after = std::abs(shape_volume(res->shape));
        if (v_before > 1e-9 &&
            (!std::isfinite(v_after) || v_after <= 0.0 || v_after >= v_before * (1.0 - 1e-7))) {
            throw std::runtime_error(
                "E_OPERATION_FAILED|OCCT Shell produced inverted or non-hollow volume (V_after >= V_before)");
        }
        {
            TopTools_IndexedMapOfShape out_faces;
            TopExp::MapShapes(res->shape, TopAbs_FACE, out_faces);
            std::vector<bool> recorded(static_cast<size_t>(out_faces.Extent()) + 1, false);
            for (int fi = 1; fi <= face_map.Extent(); ++fi) {
                const TopoDS_Shape& f = face_map(fi);
                if (mk.IsDeleted(f)) {
                    res->deleted_a_faces.push_back(static_cast<uint32_t>(fi));
                    continue;
                }
                uint32_t split_idx = 0;
                const TopTools_ListOfShape& mods = mk.Modified(f);
                if (!mods.IsEmpty()) {
                    for (TopTools_ListOfShape::Iterator it(mods); it.More(); it.Next()) {
                        std::vector<uint32_t> fids;
                        collect_resolved_face_ids(it.Value(), out_faces, fix_hist, fids);
                        for (uint32_t oid : fids) {
                            if (oid >= 1 && oid < recorded.size() && !recorded[oid]) {
                                recorded[oid] = true;
                                res->face_history.push_back({oid, 7, static_cast<uint32_t>(fi), split_idx++});
                            }
                        }
                    }
                } else {
                    std::vector<uint32_t> fids;
                    collect_resolved_face_ids(f, out_faces, fix_hist, fids);
                    for (uint32_t oid : fids) {
                        if (oid >= 1 && oid < recorded.size() && !recorded[oid]) {
                            recorded[oid] = true;
                            res->face_history.push_back({oid, 7, static_cast<uint32_t>(fi), split_idx++});
                        }
                    }
                }
                const TopTools_ListOfShape& gens = mk.Generated(f);
                uint32_t g_split = 0;
                for (TopTools_ListOfShape::Iterator it(gens); it.More(); it.Next()) {
                    std::vector<uint32_t> fids;
                    collect_resolved_face_ids(it.Value(), out_faces, fix_hist, fids);
                    for (uint32_t oid : fids) {
                        if (oid >= 1 && oid < recorded.size() && !recorded[oid]) {
                            recorded[oid] = true;
                            res->face_history.push_back({oid, 6, static_cast<uint32_t>(fi), g_split++});
                        }
                    }
                }
                if (split_idx == 0 && g_split == 0) {
                    res->deleted_a_faces.push_back(static_cast<uint32_t>(fi));
                }
            }
            // Capture rim/wall-thickness faces generated from boundary edges of removed opening faces.
            for (uint32_t fid : remove_face_ids) {
                if (fid < 1 || fid > n_faces) continue;
                uint32_t rim_split = 0;
                for (TopExp_Explorer eexp(face_map(static_cast<int>(fid)), TopAbs_EDGE);
                     eexp.More();
                     eexp.Next()) {
                    const TopTools_ListOfShape& egens = mk.Generated(eexp.Current());
                    for (TopTools_ListOfShape::Iterator it(egens); it.More(); it.Next()) {
                        std::vector<uint32_t> fids;
                        collect_resolved_face_ids(it.Value(), out_faces, fix_hist, fids);
                        for (uint32_t oid : fids) {
                            if (oid >= 1 && oid < recorded.size() && !recorded[oid]) {
                                recorded[oid] = true;
                                res->face_history.push_back({oid, 6, fid, rim_split++});
                            }
                        }
                    }
                }
            }
            attach_shell_join_edge_vertex_history(
                *res, shape.shape, mk, n_faces, out_faces, fix_hist, recorded);
        }
        return res;
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(std::string("E_OPERATION_FAILED|OCCT Shell error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in apply_shell");
    }
}

std::unique_ptr<ShapeHandle> apply_multi_thickness_shell(
    const ShapeHandle& shape,
    rust::Slice<const uint32_t> remove_face_ids,
    double default_thickness,
    rust::Slice<const uint32_t> override_face_ids,
    rust::Slice<const double> override_thicknesses) {
    OcctScopedLock lock(g_occt_kernel_mutex, "MultiShell");
    if (shape.shape.IsNull()) {
        throw std::runtime_error("E_NULL_SHAPE|MultiShell: Quellgeometrie ist leer");
    }
    if (!is_valid_pos(default_thickness, 1e-4)) {
        throw std::runtime_error("E_INVALID_INPUT|MultiShell default thickness must be finite and > 0");
    }
    if (remove_face_ids.empty()) {
        throw std::runtime_error("E_INVALID_INPUT|MultiShell requires at least one explicitly selected face to remove");
    }
    if (override_face_ids.size() != override_thicknesses.size()) {
        throw std::runtime_error("E_INVALID_INPUT|MultiShell override_face_ids and override_thicknesses length mismatch");
    }
    if (override_face_ids.empty()) {
        return apply_shell(shape, remove_face_ids, default_thickness);
    }
    try {
        TopTools_IndexedMapOfShape face_map;
        TopExp::MapShapes(shape.shape, TopAbs_FACE, face_map);
        if (face_map.IsEmpty()) {
            throw std::runtime_error("E_INVALID_INPUT|No faces available for MultiShell");
        }
        const uint32_t n_faces = safe_map_extent(face_map);
        std::vector<uint32_t> unique_removed;
        std::vector<bool> removed_mask(static_cast<size_t>(n_faces) + 1, false);
        for (uint32_t fid : remove_face_ids) {
            if (fid < 1 || fid > n_faces) {
                throw std::runtime_error("E_INVALID_INPUT|MultiShell remove face_id out of range");
            }
            if (!removed_mask[fid]) {
                removed_mask[fid] = true;
                unique_removed.push_back(fid);
            }
        }
        if (unique_removed.empty()) {
            throw std::runtime_error("E_INVALID_INPUT|No valid closing face IDs provided for MultiShell");
        }

        std::vector<std::pair<uint32_t, double>> unique_overrides;
        unique_overrides.reserve(override_face_ids.size());
        for (size_t i = 0; i < override_face_ids.size(); ++i) {
            uint32_t fid = override_face_ids[i];
            double ov_t = override_thicknesses[i];
            if (!is_valid_pos(ov_t, 1e-4)) {
                throw std::runtime_error("E_INVALID_INPUT|MultiShell per-face override thickness must be finite and > 0");
            }
            if (fid < 1 || fid > n_faces) {
                throw std::runtime_error("E_INVALID_INPUT|MultiShell override face_id out of range");
            }
            if (removed_mask[fid]) {
                continue; // cannot override offset on a removed opening face
            }
            auto existing = std::find_if(
                unique_overrides.begin(),
                unique_overrides.end(),
                [fid](const std::pair<uint32_t, double>& p) { return p.first == fid; });
            if (existing != unique_overrides.end()) {
                existing->second = ov_t;
            } else {
                unique_overrides.push_back({fid, ov_t});
            }
        }

        const double v_before_multi = std::abs(shape_volume(shape.shape));
        double min_shell_t = std::abs(default_thickness);
        for (const auto& ov : unique_overrides) {
            min_shell_t = std::min(min_shell_t, std::abs(ov.second));
        }
        const double multi_offset_tol = compute_shell_offset_tol(min_shell_t);

        const GeomAbs_JoinType join_modes[2] = {GeomAbs_Arc, GeomAbs_Intersection};
        std::unique_ptr<ShapeHandle> res;
        std::string last_err;
        for (int attempt = 0; attempt < 2; ++attempt) {
            try {
                BRepOffset_MakeOffset mk;
                mk.Initialize(
                    shape.shape,
                    -std::abs(default_thickness),
                    multi_offset_tol,
                    BRepOffset_Skin,
                    Standard_False,
                    Standard_False,
                    join_modes[attempt],
                    Standard_True,
                    Standard_False);

                for (uint32_t fid : unique_removed) {
                    mk.AddFace(TopoDS::Face(face_map(static_cast<int>(fid))));
                }
                for (const auto& ov : unique_overrides) {
                    mk.SetOffsetOnFace(
                        TopoDS::Face(face_map(static_cast<int>(ov.first))),
                        -std::abs(ov.second));
                }

                mk.MakeThickSolid();
                if (!mk.IsDone()) {
                    last_err = "E_OPERATION_FAILED|OCCT Multi-Thickness Shell failed — try smaller wall thicknesses";
                    continue;
                }
                TopoDS_Shape raw_shell = mk.Shape();
                Handle(BRepTools_History) pre_fix_hist;
                if (attempt == 1) {
                    const ShapeFixBudgetCpp sh_budget =
                        compute_shape_fix_budget_for_shape(raw_shell);
                    Handle(ShapeFix_Shape) fix = new ShapeFix_Shape(raw_shell);
                    apply_shape_fix_budget(fix, sh_budget);
                    fix->Perform();
                    if (!fix->Shape().IsNull()) {
                        raw_shell = fix->Shape();
                        if (!fix->Context().IsNull()) {
                            pre_fix_hist = fix->Context()->History();
                        }
                    }
                }
                Handle(BRepTools_History) fin_fix_hist;
                res = finalize_solid(raw_shell, "MultiShell", &fin_fix_hist);
                const double v_after_multi = std::abs(shape_volume(res->shape));
                if (v_before_multi > 1e-9 &&
                    (!std::isfinite(v_after_multi) || v_after_multi <= 0.0 ||
                     v_after_multi >= v_before_multi * (1.0 - 1e-7))) {
                    last_err =
                        "E_OPERATION_FAILED|OCCT MultiShell produced inverted or non-hollow volume (V_after >= V_before)";
                    res.reset();
                    continue;
                }
                Handle(BRepTools_History) fix_hist = pre_fix_hist;
                if (!fin_fix_hist.IsNull()) {
                    if (fix_hist.IsNull()) {
                        fix_hist = fin_fix_hist;
                    } else {
                        Handle(BRepTools_History) merged = new BRepTools_History();
                        merged->Merge(fix_hist);
                        merged->Merge(fin_fix_hist);
                        fix_hist = merged;
                    }
                }
                {
                    TopTools_IndexedMapOfShape out_faces;
                    TopExp::MapShapes(res->shape, TopAbs_FACE, out_faces);
                    std::vector<bool> recorded(static_cast<size_t>(out_faces.Extent()) + 1, false);
                    for (int fi = 1; fi <= face_map.Extent(); ++fi) {
                        const TopoDS_Shape& f = face_map(fi);
                        if (mk.IsDeleted(f)) {
                            res->deleted_a_faces.push_back(static_cast<uint32_t>(fi));
                            continue;
                        }
                        uint32_t split_idx = 0;
                        const TopTools_ListOfShape& mods = mk.Modified(f);
                        if (!mods.IsEmpty()) {
                            for (TopTools_ListOfShape::Iterator it(mods); it.More(); it.Next()) {
                                std::vector<uint32_t> fids;
                                collect_resolved_face_ids(it.Value(), out_faces, fix_hist, fids);
                                for (uint32_t oid : fids) {
                                    if (oid >= 1 && oid < recorded.size() && !recorded[oid]) {
                                        recorded[oid] = true;
                                        res->face_history.push_back({oid, 7, static_cast<uint32_t>(fi), split_idx++});
                                    }
                                }
                            }
                        } else {
                            std::vector<uint32_t> fids;
                            collect_resolved_face_ids(f, out_faces, fix_hist, fids);
                            for (uint32_t oid : fids) {
                                if (oid >= 1 && oid < recorded.size() && !recorded[oid]) {
                                    recorded[oid] = true;
                                    res->face_history.push_back({oid, 7, static_cast<uint32_t>(fi), split_idx++});
                                }
                            }
                        }
                        const TopTools_ListOfShape& gens = mk.Generated(f);
                        uint32_t g_split = 0;
                        for (TopTools_ListOfShape::Iterator it(gens); it.More(); it.Next()) {
                            std::vector<uint32_t> fids;
                            collect_resolved_face_ids(it.Value(), out_faces, fix_hist, fids);
                            for (uint32_t oid : fids) {
                                if (oid >= 1 && oid < recorded.size() && !recorded[oid]) {
                                    recorded[oid] = true;
                                    res->face_history.push_back({oid, 6, static_cast<uint32_t>(fi), g_split++});
                                }
                            }
                        }
                        if (split_idx == 0 && g_split == 0) {
                            res->deleted_a_faces.push_back(static_cast<uint32_t>(fi));
                        }
                    }
                    for (uint32_t fid : unique_removed) {
                        uint32_t rim_split = 0;
                        for (TopExp_Explorer eexp(face_map(static_cast<int>(fid)), TopAbs_EDGE);
                             eexp.More();
                             eexp.Next()) {
                            const TopTools_ListOfShape& egens = mk.Generated(eexp.Current());
                            for (TopTools_ListOfShape::Iterator it(egens); it.More(); it.Next()) {
                                std::vector<uint32_t> fids;
                                collect_resolved_face_ids(it.Value(), out_faces, fix_hist, fids);
                                for (uint32_t oid : fids) {
                                    if (oid >= 1 && oid < recorded.size() && !recorded[oid]) {
                                        recorded[oid] = true;
                                        res->face_history.push_back({oid, 6, fid, rim_split++});
                                    }
                                }
                            }
                        }
                    }
                    attach_shell_join_edge_vertex_history(
                        *res, shape.shape, mk, n_faces, out_faces, fix_hist, recorded);
                }
                break;
            } catch (const std::exception& e) {
                std::string msg = e.what();
                if (msg.rfind("E_INVALID_INPUT|", 0) == 0) {
                    throw;
                }
                last_err = msg;
                res.reset();
            } catch (const Standard_Failure& ex) {
                last_err = std::string("E_OPERATION_FAILED|OCCT MultiShell error: ") + occt_err_msg(ex);
                res.reset();
            }
        }
        if (!res) {
            // Attempt 2 (Constructive Boolean Fallback, e.g. variable-radius BSpline fillets
            // meeting an overridden floor/wall on Linux OCCT 7.6):
            // 1. Build uniform base shell at `default_thickness`.
            // 2. For each overridden face with `|ov_t - default_thickness| > 1e-4`, construct an
            //    inward wall slab clipped strictly to `shape.shape` via `Common`, then `Fuse`
            //    (when `ov_t > default_thickness`) or `Cut` the interior difference (when
            //    `ov_t < default_thickness`), preserving full TNP `face_history`.
            try {
                const double def_t = std::abs(default_thickness);
                std::unique_ptr<ShapeHandle> shell_acc =
                    apply_shell(shape, remove_face_ids, def_t);

                const std::vector<uint32_t> base_deleted_a = shell_acc->deleted_a_faces;
                struct FaceProv {
                    uint8_t role = 7;
                    uint32_t source_id = 1;
                };
                TopTools_IndexedMapOfShape cur_faces;
                TopExp::MapShapes(shell_acc->shape, TopAbs_FACE, cur_faces);
                std::vector<FaceProv> cur_prov(static_cast<size_t>(cur_faces.Extent()) + 1);
                for (const auto& h : shell_acc->face_history) {
                    if (h.out_face_id >= 1 && h.out_face_id < cur_prov.size()) {
                        cur_prov[h.out_face_id] = FaceProv{h.role, h.source_id};
                    }
                }

                Bnd_Box sbox;
                BRepBndLib::Add(shape.shape, sbox);
                double xmin = -100.0, ymin = -100.0, zmin = -100.0;
                double xmax = 100.0, ymax = 100.0, zmax = 100.0;
                if (!sbox.IsVoid()) {
                    sbox.Get(xmin, ymin, zmin, xmax, ymax, zmax);
                }
                const double diag = std::sqrt(
                    (xmax - xmin) * (xmax - xmin) +
                    (ymax - ymin) * (ymax - ymin) +
                    (zmax - zmin) * (zmax - zmin));
                const double span = std::max(500.0, diag * 4.0 + 100.0);
                const gp_Pnt bbox_center(
                    0.5 * (xmin + xmax),
                    0.5 * (ymin + ymax),
                    0.5 * (zmin + zmax));

                auto build_inward_wall_slab = [&](uint32_t fid,
                                                  const TopoDS_Face& base_face,
                                                  double thick) -> std::unique_ptr<ShapeHandle> {
                    BRepAdaptor_Surface surf(base_face, Standard_True);
                    if (surf.GetType() == GeomAbs_Plane) {
                        gp_Dir out_n = planar_face_outward_normal(base_face, surf);
                        gp_Vec out_v(out_n);
                        gp_Pnt p0 = surf.Plane().Location();

                        // Check if `base_face` lies on an extremal outer plane of `shape.shape`
                        // with no distinct coplanar step face. When true, slicing `shape.shape`
                        // with a wide half-space box avoids tangent BSpline-fillet/prism seams.
                        bool is_extremal = true;
                        for (TopExp_Explorer vexp(shape.shape, TopAbs_VERTEX);
                             vexp.More();
                             vexp.Next()) {
                            gp_Pnt vp = BRep_Tool::Pnt(TopoDS::Vertex(vexp.Current()));
                            if (gp_Vec(p0, vp).Dot(out_v) > 1e-2) {
                                is_extremal = false;
                                break;
                            }
                        }
                        if (is_extremal) {
                            for (uint32_t other_id = 1; other_id <= n_faces; ++other_id) {
                                if (other_id == fid) {
                                    continue;
                                }
                                const TopoDS_Face& of =
                                    TopoDS::Face(face_map(static_cast<int>(other_id)));
                                BRepAdaptor_Surface osurf(of, Standard_True);
                                if (osurf.GetType() == GeomAbs_Plane) {
                                    gp_Dir on = planar_face_outward_normal(of, osurf);
                                    if (on.Dot(out_n) > 0.999) {
                                        GProp_GProps op;
                                        BRepGProp::SurfaceProperties(of, op);
                                        if (std::abs(gp_Vec(p0, op.CentreOfMass()).Dot(out_v)) <
                                            1e-3) {
                                            is_extremal = false;
                                            break;
                                        }
                                    }
                                }
                            }
                        }

                        if (is_extremal) {
                            try {
                                gp_Vec in_v = -out_v;
                                gp_Dir in_dir(in_v);
                                gp_Vec ref_up = std::abs(in_dir.Y()) < 0.9
                                    ? gp_Vec(0.0, 1.0, 0.0)
                                    : gp_Vec(1.0, 0.0, 0.0);
                                gp_Vec uvec = ref_up.Crossed(in_v);
                                uvec.Normalize();
                                gp_Vec vvec = in_v.Crossed(uvec);
                                vvec.Normalize();

                                // Project bbox center onto plane, then step 0.5 mm outward so
                                // Common has zero coplanar ambiguity on `base_face`.
                                double c_off = gp_Vec(p0, bbox_center).Dot(out_v);
                                gp_Pnt pln_c = bbox_center.Translated(-out_v * c_off);
                                gp_Pnt box_org = pln_c
                                    .Translated(out_v * 0.5)
                                    .Translated(-uvec * span)
                                    .Translated(-vvec * span);
                                gp_Ax2 ax2(box_org, in_dir, gp_Dir(uvec));
                                BRepPrimAPI_MakeBox mk_wide_box(ax2, 2.0 * span, 2.0 * span, thick + 0.5);
                                if (mk_wide_box.IsDone() && !mk_wide_box.Shape().IsNull()) {
                                    return run_boolean_with_healing<BRepAlgoAPI_Common>(
                                        shape.shape, mk_wide_box.Shape(), "MultiShellSlabCommon");
                                }
                            } catch (const OcctCancelledError&) {
                                throw;
                            } catch (...) {
                            }
                        }

                        BRepPrimAPI_MakePrism prism(base_face, out_v * (-thick), Standard_True);
                        prism.Build();
                        if (!prism.IsDone() || prism.Shape().IsNull()) {
                            throw std::runtime_error(
                                "E_OPERATION_FAILED|MultiShell fallback planar prism failed");
                        }
                        TopoDS_Shape prism_solid = prism.Shape();
                        if (shape_volume(prism_solid) < 0.0) {
                            prism_solid.Reverse();
                        }
                        return run_boolean_with_healing<BRepAlgoAPI_Common>(
                            shape.shape, prism_solid, "MultiShellPrismCommon");
                    }

                    auto curved_slab = thicken_curved_face_one_side(base_face, -thick);
                    return run_boolean_with_healing<BRepAlgoAPI_Common>(
                        shape.shape, curved_slab->shape, "MultiShellCurvedCommon");
                };

                auto remap_provenance = [&](ShapeHandle& next_sh, uint32_t ov_fid) {
                    TopTools_IndexedMapOfShape next_faces;
                    TopExp::MapShapes(next_sh.shape, TopAbs_FACE, next_faces);
                    std::vector<FaceProv> next_prov(static_cast<size_t>(next_faces.Extent()) + 1);
                    std::vector<bool> has_prov(static_cast<size_t>(next_faces.Extent()) + 1, false);

                    for (const auto& h : next_sh.face_history) {
                        if (h.out_face_id < 1 || h.out_face_id >= next_prov.size()) {
                            continue;
                        }
                        FaceProv cand{6, ov_fid};
                        if (h.role == 7 && h.source_id >= 1 && h.source_id < cur_prov.size()) {
                            cand = cur_prov[h.source_id];
                        }
                        if (!has_prov[h.out_face_id] ||
                            (next_prov[h.out_face_id].role != 7 && cand.role == 7)) {
                            next_prov[h.out_face_id] = cand;
                            has_prov[h.out_face_id] = true;
                        }
                    }

                    next_sh.face_history.clear();
                    std::map<std::pair<uint8_t, uint32_t>, uint32_t> split_counts;
                    for (uint32_t ofid = 1; ofid < next_prov.size(); ++ofid) {
                        FaceProv fp = has_prov[ofid] ? next_prov[ofid] : FaceProv{6, ov_fid};
                        uint32_t& split_idx = split_counts[{fp.role, fp.source_id}];
                        next_sh.face_history.push_back({ofid, fp.role, fp.source_id, split_idx++});
                    }
                    cur_prov = std::move(next_prov);
                };

                for (const auto& ov : unique_overrides) {
                    const uint32_t fid = ov.first;
                    const double target_t = std::abs(ov.second);
                    if (std::abs(target_t - def_t) <= 1e-4) {
                        continue;
                    }
                    const TopoDS_Face& orig_face = TopoDS::Face(face_map(static_cast<int>(fid)));
                    BRepBuilderAPI_Copy fcopy(orig_face, Standard_True);
                    TopoDS_Face base_face = (fcopy.IsDone() && !fcopy.Shape().IsNull())
                        ? TopoDS::Face(fcopy.Shape())
                        : orig_face;

                    if (target_t > def_t) {
                        auto inner_slab = build_inward_wall_slab(fid, base_face, target_t);
                        auto fused = run_boolean_with_healing<BRepAlgoAPI_Fuse>(
                            shell_acc->shape, inner_slab->shape, "MultiShellFuse");
                        remap_provenance(*fused, fid);
                        shell_acc = std::move(fused);
                    } else {
                        BRepAdaptor_Surface surf(base_face, Standard_True);
                        std::unique_ptr<ShapeHandle> cut_tool;
                        if (surf.GetType() == GeomAbs_Plane) {
                            auto void_def = run_boolean_with_healing<BRepAlgoAPI_Cut>(
                                shape.shape, shell_acc->shape, "MultiShellVoid");
                            gp_Dir out_n = planar_face_outward_normal(base_face, surf);
                            gp_Trsf shift;
                            shift.SetTranslation(gp_Vec(out_n) * (def_t - target_t));
                            BRepBuilderAPI_Transform xf(void_def->shape, shift, Standard_True);
                            if (!xf.IsDone() || xf.Shape().IsNull()) {
                                throw std::runtime_error(
                                    "E_OPERATION_FAILED|MultiShell thinner wall shift failed");
                            }
                            auto zone = build_inward_wall_slab(fid, base_face, def_t + 0.05);
                            cut_tool = run_boolean_with_healing<BRepAlgoAPI_Common>(
                                xf.Shape(), zone->shape, "MultiShellThinZone");
                        } else {
                            auto slab_def = build_inward_wall_slab(fid, base_face, def_t);
                            auto slab_ov = build_inward_wall_slab(fid, base_face, target_t);
                            cut_tool = run_boolean_with_healing<BRepAlgoAPI_Cut>(
                                slab_def->shape, slab_ov->shape, "MultiShellThinDiff");
                        }
                        auto thinned = run_boolean_with_healing<BRepAlgoAPI_Cut>(
                            shell_acc->shape, cut_tool->shape, "MultiShellThinCut");
                        remap_provenance(*thinned, fid);
                        shell_acc = std::move(thinned);
                    }
                }

                shell_acc->deleted_a_faces = base_deleted_a;
                shell_acc->deleted_b_faces.clear();
                const double v_after_fb = std::abs(shape_volume(shell_acc->shape));
                if (v_before_multi > 1e-9 &&
                    (!std::isfinite(v_after_fb) || v_after_fb <= 0.0 ||
                     v_after_fb >= v_before_multi * (1.0 - 1e-7))) {
                    throw std::runtime_error(
                        "E_OPERATION_FAILED|OCCT MultiShell fallback produced inverted or non-hollow volume");
                }
                res = std::move(shell_acc);
            } catch (const std::exception& e) {
                last_err = e.what();
                res.reset();
            } catch (const Standard_Failure& ex) {
                last_err =
                    std::string("E_OPERATION_FAILED|OCCT MultiShell fallback error: ") +
                    occt_err_msg(ex);
                res.reset();
            }
        }
        if (!res) {
            throw std::runtime_error(last_err.empty()
                ? "E_OPERATION_FAILED|OCCT Multi-Thickness Shell failed"
                : last_err);
        }
        return res;
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(std::string("E_OPERATION_FAILED|OCCT MultiShell error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in apply_multi_thickness_shell");
    }
}

static TopoDS_Shape promote_shell_to_solid_if_needed(const TopoDS_Shape& in) {
    if (in.IsNull() || has_any_solid(in)) {
        return in;
    }
    TopExp_Explorer sexp(in, TopAbs_SHELL);
    if (sexp.More()) {
        TopoDS_Shell shell = TopoDS::Shell(sexp.Current());
        BRepBuilderAPI_MakeSolid mk_solid(shell);
        if (mk_solid.IsDone() && !mk_solid.Solid().IsNull()) {
            return mk_solid.Solid();
        }
    }
    return in;
}

static std::unique_ptr<ShapeHandle> thicken_curved_face_one_side(
    const TopoDS_Face& target_face,
    double offset_mm) {
    std::string last_err;

    // Primary path: MakeThickSolidByJoin (BRepOffset_Skin, GeomAbs_Arc)
    try {
        const double curved_offset_tol = compute_shell_offset_tol(offset_mm);
        TopTools_ListOfShape empty_closing;
        BRepOffsetAPI_MakeThickSolid mk;
        mk.MakeThickSolidByJoin(
            target_face,
            empty_closing,
            offset_mm,
            curved_offset_tol,
            BRepOffset_Skin,
            Standard_False,
            Standard_False,
            GeomAbs_Arc);
        if (mk.IsDone() && !mk.Shape().IsNull()) {
            TopoDS_Shape res = promote_shell_to_solid_if_needed(mk.Shape());
            return finalize_solid(res, "ThickenFaceCurvedJoin");
        }
    } catch (const Standard_Failure& ex) {
        last_err = occt_err_msg(ex);
    } catch (const std::exception& ex) {
        last_err = ex.what();
    }

    // Fallback path: MakeThickSolidBySimple (handles single faces / seams cleanly)
    try {
        BRepOffsetAPI_MakeThickSolid mk_simple;
        mk_simple.MakeThickSolidBySimple(target_face, offset_mm);
        if (mk_simple.IsDone() && !mk_simple.Shape().IsNull()) {
            TopoDS_Shape res = promote_shell_to_solid_if_needed(mk_simple.Shape());
            return finalize_solid(res, "ThickenFaceCurvedSimple");
        }
    } catch (const Standard_Failure& ex) {
        if (last_err.empty()) {
            last_err = occt_err_msg(ex);
        }
    } catch (const std::exception& ex) {
        if (last_err.empty()) {
            last_err = ex.what();
        }
    }

    throw std::runtime_error(
        "E_OPERATION_FAILED|ThickenFace curved surface thickening failed" +
        (last_err.empty() ? std::string("") : std::string(": ") + last_err));
}

static bool offset_single_face_shape(
    const TopoDS_Face& target_face,
    double offset_mm,
    TopoDS_Face& out_face) {
    try {
        BRepOffsetAPI_MakeOffsetShape mk;
        mk.PerformByJoin(
            target_face,
            offset_mm,
            1e-3,
            BRepOffset_Skin,
            Standard_False,
            Standard_False,
            GeomAbs_Arc);
        if (mk.IsDone() && !mk.Shape().IsNull()) {
            if (mk.Shape().ShapeType() == TopAbs_FACE) {
                out_face = TopoDS::Face(mk.Shape());
                return true;
            }
            TopExp_Explorer exp(mk.Shape(), TopAbs_FACE);
            if (exp.More()) {
                out_face = TopoDS::Face(exp.Current());
                return true;
            }
        }
    } catch (const Standard_Failure&) {
    }

    try {
        BRepOffsetAPI_MakeOffsetShape mk_simple;
        mk_simple.PerformBySimple(target_face, offset_mm);
        if (mk_simple.IsDone() && !mk_simple.Shape().IsNull()) {
            if (mk_simple.Shape().ShapeType() == TopAbs_FACE) {
                out_face = TopoDS::Face(mk_simple.Shape());
                return true;
            }
            TopExp_Explorer exp(mk_simple.Shape(), TopAbs_FACE);
            if (exp.More()) {
                out_face = TopoDS::Face(exp.Current());
                return true;
            }
        }
    } catch (const Standard_Failure&) {
    }

    return false;
}

std::unique_ptr<ShapeHandle> thicken_face_shape(
    const ShapeHandle& shape,
    uint32_t face_id,
    double thickness_mm,
    bool both_sides) {
    OcctScopedLock lock(g_occt_kernel_mutex, "ThickenFace");
    if (shape.shape.IsNull()) {
        throw std::runtime_error("E_NULL_SHAPE|ThickenFace: Quellgeometrie ist leer");
    }
    if (!is_valid_pos(thickness_mm, 1e-4)) {
        throw std::runtime_error("E_INVALID_INPUT|ThickenFace thickness_mm must be finite and > 1e-4");
    }
    try {
        TopTools_IndexedMapOfShape face_map;
        TopExp::MapShapes(shape.shape, TopAbs_FACE, face_map);
        if (!valid_map_id(face_id, face_map)) {
            throw std::runtime_error(
                "E_INVALID_INPUT|ThickenFace: face_id " + std::to_string(face_id) +
                " out of bounds (1..=" + std::to_string(safe_map_extent(face_map)) + ")");
        }
        const TopoDS_Face& orig_face = TopoDS::Face(face_map(static_cast<int>(face_id)));
        BRepBuilderAPI_Copy fcopy(orig_face, Standard_True);
        TopoDS_Face base_face = (fcopy.IsDone() && !fcopy.Shape().IsNull())
            ? TopoDS::Face(fcopy.Shape())
            : orig_face;

        BRepAdaptor_Surface surf(base_face, Standard_True);
        if (surf.GetType() == GeomAbs_Plane) {
            gp_Dir n = planar_face_outward_normal(base_face, surf);
            gp_Vec nvec(n);
            TopoDS_Shape start_face = base_face;
            if (both_sides) {
                gp_Trsf shift;
                shift.SetTranslation(nvec * (-0.5 * thickness_mm));
                BRepBuilderAPI_Transform xf(base_face, shift, Standard_True);
                if (!xf.IsDone() || xf.Shape().IsNull()) {
                    throw std::runtime_error("E_OPERATION_FAILED|ThickenFace planar symmetric shift failed");
                }
                start_face = xf.Shape();
            }
            BRepPrimAPI_MakePrism prism(start_face, nvec * thickness_mm, Standard_True);
            prism.Build();
            if (!prism.IsDone() || prism.Shape().IsNull()) {
                throw std::runtime_error("E_OPERATION_FAILED|ThickenFace planar MakePrism failed");
            }
            Handle(BRepTools_History) fix_hist;
            auto res = finalize_solid(prism.Shape(), "ThickenFacePlanar", &fix_hist);
            attach_prism_history(*res, prism, start_face, fix_hist);
            return res;
        }

        // Curved / cylindrical / conical / spherical / freeform face
        if (!both_sides) {
            return thicken_curved_face_one_side(base_face, thickness_mm);
        }

        // Symmetric curved thickening: shift face by -thickness/2 then thicken by +thickness.
        TopoDS_Face shifted_face;
        if (offset_single_face_shape(base_face, -0.5 * thickness_mm, shifted_face)) {
            try {
                return thicken_curved_face_one_side(shifted_face, thickness_mm);
            } catch (const std::exception&) {
            }
        }
        // Fallback: thicken both half-sides independently and fuse.
        auto pos_half = thicken_curved_face_one_side(base_face, 0.5 * thickness_mm);
        auto neg_half = thicken_curved_face_one_side(base_face, -0.5 * thickness_mm);
        return run_boolean_with_healing<BRepAlgoAPI_Fuse>(
            pos_half->shape, neg_half->shape, "ThickenFaceCurvedBothSides");
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(
            std::string("E_OPERATION_FAILED|OCCT ThickenFace error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in thicken_face_shape");
    }
}

std::unique_ptr<ShapeHandle> make_fill_boundary_patch(
    rust::Slice<const double> flat_xyz,
    double thickness_mm) {
    OcctScopedLock lock(g_occt_kernel_mutex, "FillBoundaryPatch");
    if (flat_xyz.size() < 9 || (flat_xyz.size() % 3) != 0) {
        throw std::runtime_error("E_INVALID_INPUT|FillBoundaryPatch requires at least 3 3D boundary points");
    }
    if (!std::isfinite(thickness_mm) || thickness_mm < 0.05 || thickness_mm > 500.0) {
        throw std::runtime_error(
            "E_INVALID_INPUT|FillBoundaryPatch thickness_mm must be finite and in [0.05, 500.0]");
    }
    try {
        const size_t raw_n = flat_xyz.size() / 3;
        std::vector<gp_Pnt> pts;
        pts.reserve(raw_n);
        for (size_t i = 0; i < raw_n; ++i) {
            double x = flat_xyz[3 * i];
            double y = flat_xyz[3 * i + 1];
            double z = flat_xyz[3 * i + 2];
            if (!is_valid_coord(x) || !is_valid_coord(y) || !is_valid_coord(z)) {
                throw std::runtime_error(
                    "E_INVALID_INPUT|FillBoundaryPatch contains non-finite or out-of-range coordinates");
            }
            gp_Pnt p(x, y, z);
            if (pts.empty() || pts.back().Distance(p) > 1e-5) {
                pts.push_back(p);
            }
        }
        while (pts.size() > 1 && pts.front().Distance(pts.back()) <= 1e-5) {
            pts.pop_back();
        }
        if (pts.size() < 3) {
            throw std::runtime_error(
                "E_INVALID_INPUT|FillBoundaryPatch requires at least 3 distinct 3D boundary points");
        }

        // Compute Newell normal and verify non-collinearity
        double nx = 0.0, ny = 0.0, nz = 0.0;
        double cx = 0.0, cy = 0.0, cz = 0.0;
        double min_x = pts[0].X(), max_x = pts[0].X();
        double min_y = pts[0].Y(), max_y = pts[0].Y();
        double min_z = pts[0].Z(), max_z = pts[0].Z();
        for (size_t i = 0; i < pts.size(); ++i) {
            const gp_Pnt& a = pts[i];
            const gp_Pnt& b = pts[(i + 1) % pts.size()];
            nx += (a.Y() - b.Y()) * (a.Z() + b.Z());
            ny += (a.Z() - b.Z()) * (a.X() + b.X());
            nz += (a.X() - b.X()) * (a.Y() + b.Y());
            cx += a.X();
            cy += a.Y();
            cz += a.Z();
            min_x = std::min(min_x, a.X());
            max_x = std::max(max_x, a.X());
            min_y = std::min(min_y, a.Y());
            max_y = std::max(max_y, a.Y());
            min_z = std::min(min_z, a.Z());
            max_z = std::max(max_z, a.Z());
        }
        gp_Pnt centroid(
            cx / static_cast<double>(pts.size()),
            cy / static_cast<double>(pts.size()),
            cz / static_cast<double>(pts.size()));
        double diag = std::sqrt(
            (max_x - min_x) * (max_x - min_x) +
            (max_y - min_y) * (max_y - min_y) +
            (max_z - min_z) * (max_z - min_z));

        double max_cross = 0.0;
        gp_Vec fallback_normal(0.0, 0.0, 0.0);
        for (size_t i = 1; i + 1 < pts.size(); ++i) {
            gp_Vec v1(pts[0], pts[i]);
            gp_Vec v2(pts[0], pts[i + 1]);
            gp_Vec cr = v1.Crossed(v2);
            double mag = cr.Magnitude();
            if (mag > max_cross) {
                max_cross = mag;
                fallback_normal = cr;
            }
        }
        if (max_cross < 1e-6) {
            throw std::runtime_error(
                "E_INVALID_INPUT|FillBoundaryPatch: boundary points are collinear or degenerate");
        }

        gp_Vec newell(nx, ny, nz);
        gp_Vec ref_normal = (newell.Magnitude() >= 1e-6) ? newell : fallback_normal;
        ref_normal.Normalize();

        double max_plane_dev = 0.0;
        for (const auto& p : pts) {
            double dev = std::abs(gp_Vec(centroid, p).Dot(ref_normal));
            if (dev > max_plane_dev) {
                max_plane_dev = dev;
            }
        }
        const bool is_coplanar = (max_plane_dev <= std::max(1e-4, diag * 1e-5));

        if (is_coplanar) {
            BRepBuilderAPI_MakePolygon poly;
            for (const auto& p : pts) {
                poly.Add(p);
            }
            poly.Close();
            if (!poly.IsDone()) {
                throw std::runtime_error("E_OPERATION_FAILED|FillBoundaryPatch: OCCT MakePolygon failed");
            }
            BRepBuilderAPI_MakeFace mk_face(poly.Wire(), Standard_True);
            if (!mk_face.IsDone() || mk_face.Face().IsNull()) {
                throw std::runtime_error("E_OPERATION_FAILED|FillBoundaryPatch: OCCT MakeFace failed");
            }
            TopoDS_Face face = mk_face.Face();
            gp_Vec extrude_dir = ref_normal;
            BRepAdaptor_Surface surf(face, Standard_True);
            if (surf.GetType() == GeomAbs_Plane) {
                gp_Dir fn = planar_face_outward_normal(face, surf);
                extrude_dir = gp_Vec(fn);
            }
            BRepPrimAPI_MakePrism prism(face, extrude_dir * thickness_mm, Standard_True);
            prism.Build();
            if (!prism.IsDone() || prism.Shape().IsNull()) {
                throw std::runtime_error("E_OPERATION_FAILED|FillBoundaryPatch: planar MakePrism failed");
            }
            return finalize_solid(prism.Shape(), "FillBoundaryPatchPlanar");
        }

        // Non-planar 3D boundary: Coons/plate filling surface via BRepOffsetAPI_MakeFilling
        BRepOffsetAPI_MakeFilling filler(
            3, 15, 2, Standard_False, 1e-4, 1e-3, 0.01, 0.1, 8, 9);
        for (size_t i = 0; i < pts.size(); ++i) {
            const gp_Pnt& a = pts[i];
            const gp_Pnt& b = pts[(i + 1) % pts.size()];
            BRepBuilderAPI_MakeEdge mk_edge(a, b);
            if (!mk_edge.IsDone()) {
                throw std::runtime_error("E_OPERATION_FAILED|FillBoundaryPatch: OCCT MakeEdge failed");
            }
            filler.Add(mk_edge.Edge(), GeomAbs_C0, Standard_True);
        }
        filler.Build();
        if (!filler.IsDone() || filler.Shape().IsNull()) {
            throw std::runtime_error("E_OPERATION_FAILED|FillBoundaryPatch: OCCT MakeFilling failed");
        }
        TopoDS_Shape filled_shape = filler.Shape();
        TopoDS_Face patch_face;
        if (filled_shape.ShapeType() == TopAbs_FACE) {
            patch_face = TopoDS::Face(filled_shape);
        } else {
            TopExp_Explorer fexp(filled_shape, TopAbs_FACE);
            if (!fexp.More()) {
                throw std::runtime_error(
                    "E_OPERATION_FAILED|FillBoundaryPatch: MakeFilling produced no face");
            }
            patch_face = TopoDS::Face(fexp.Current());
        }

        // Compute mean surface normal on a 5x5 interior UV grid
        BRepAdaptor_Surface surf(patch_face, Standard_True);
        double umin = 0.0, umax = 0.0, vmin = 0.0, vmax = 0.0;
        BRepTools::UVBounds(patch_face, umin, umax, vmin, vmax);
        gp_Vec sum_n(0.0, 0.0, 0.0);
        if (std::isfinite(umin) && std::isfinite(umax) &&
            std::isfinite(vmin) && std::isfinite(vmax) &&
            (umax - umin) > 1e-9 && (vmax - vmin) > 1e-9) {
            constexpr int GRID = 5;
            for (int iu = 1; iu <= GRID; ++iu) {
                double u = umin + (umax - umin) * (static_cast<double>(iu) / (GRID + 1));
                for (int iv = 1; iv <= GRID; ++iv) {
                    double v = vmin + (vmax - vmin) * (static_cast<double>(iv) / (GRID + 1));
                    gp_Pnt p;
                    gp_Vec du, dv;
                    surf.D1(u, v, p, du, dv);
                    gp_Vec n_uv = du.Crossed(dv);
                    if (patch_face.Orientation() == TopAbs_REVERSED) {
                        n_uv.Reverse();
                    }
                    double m = n_uv.Magnitude();
                    if (std::isfinite(m) && m > 1e-12) {
                        sum_n += n_uv * (1.0 / m);
                    }
                }
            }
        }
        gp_Vec mean_normal = (sum_n.Magnitude() > 1e-6) ? sum_n : ref_normal;
        mean_normal.Normalize();

        BRepPrimAPI_MakePrism prism(patch_face, mean_normal * thickness_mm, Standard_True);
        prism.Build();
        if (!prism.IsDone() || prism.Shape().IsNull()) {
            throw std::runtime_error("E_OPERATION_FAILED|FillBoundaryPatch: 3D MakePrism failed");
        }
        return finalize_solid(prism.Shape(), "FillBoundaryPatch3D");
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(
            std::string("E_OPERATION_FAILED|OCCT FillBoundaryPatch error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in make_fill_boundary_patch");
    }
}

// Assembles a set of closed TopoDS_Shells into one or more TopoDS_Solids while correctly
// classifying nested shells as internal void cavities (odd nesting depth, negative shell
// orientation so hollow volume = V_outer - V_inner) vs disjoint/nested-core outer bodies
// (even nesting depth, positive shell orientation).
static TopoDS_Shape assemble_solids_with_cavities(
    const std::vector<TopoDS_Shell>& shells,
    int* out_outer_solid_count) {
    struct ShellCandidate {
        TopoDS_Shell outward_shell;
        TopoDS_Solid pos_solid;
        double vol = 0.0;
        gp_Pnt sample_pt;
        int depth = 0;
        int parent_idx = -1;
        size_t body_idx = 0;
    };

    BRep_Builder bb;
    std::vector<ShellCandidate> entries;
    entries.reserve(shells.size());

    for (const TopoDS_Shell& raw_sh : shells) {
        if (raw_sh.IsNull()) {
            continue;
        }
        TopoDS_Solid test_sol;
        bb.MakeSolid(test_sol);
        bb.Add(test_sol, raw_sh);
        GProp_GProps gp;
        BRepGProp::VolumeProperties(test_sol, gp);
        double v = gp.Mass();
        if (!std::isfinite(v) || std::abs(v) <= 1e-9) {
            continue;
        }
        TopoDS_Shell out_sh = (v > 0.0) ? raw_sh : TopoDS::Shell(raw_sh.Reversed());
        TopoDS_Solid pos_sol;
        bb.MakeSolid(pos_sol);
        bb.Add(pos_sol, out_sh);

        gp_Pnt sample(0.0, 0.0, 0.0);
        bool have_sample = false;
        for (TopExp_Explorer fexp(out_sh, TopAbs_FACE); fexp.More() && !have_sample; fexp.Next()) {
            const TopoDS_Face& f = TopoDS::Face(fexp.Current());
            double umin = 0.0, umax = 0.0, vmin = 0.0, vmax = 0.0;
            BRepTools::UVBounds(f, umin, umax, vmin, vmax);
            if (!std::isfinite(umin) || !std::isfinite(umax) ||
                !std::isfinite(vmin) || !std::isfinite(vmax)) {
                continue;
            }
            try {
                BRepTopAdaptor_FClass2d fcls(f, Precision::PConfusion());
                BRepAdaptor_Surface surf(f, Standard_False);
                auto try_uv = [&](double u, double v_uv) -> bool {
                    TopAbs_State st = fcls.Perform(gp_Pnt2d(u, v_uv), Standard_True);
                    if (st == TopAbs_IN || st == TopAbs_ON) {
                        gp_Pnt pt = surf.Value(u, v_uv);
                        if (std::isfinite(pt.X()) && std::isfinite(pt.Y()) && std::isfinite(pt.Z())) {
                            sample = pt;
                            have_sample = true;
                            return true;
                        }
                    }
                    return false;
                };
                if (try_uv(0.5 * (umin + umax), 0.5 * (vmin + vmax))) {
                    break;
                }
                constexpr int kGrid = 5;
                for (int iu = 1; iu <= kGrid && !have_sample; ++iu) {
                    double u = umin + (umax - umin) * (static_cast<double>(iu) / (kGrid + 1));
                    for (int iv = 1; iv <= kGrid && !have_sample; ++iv) {
                        double v_uv = vmin + (vmax - vmin) * (static_cast<double>(iv) / (kGrid + 1));
                        try_uv(u, v_uv);
                    }
                }
            } catch (const Standard_Failure&) {
            }
        }
        if (!have_sample) {
            TopExp_Explorer vexp(out_sh, TopAbs_VERTEX);
            if (!vexp.More()) {
                continue;
            }
            sample = BRep_Tool::Pnt(TopoDS::Vertex(vexp.Current()));
        }

        ShellCandidate c;
        c.outward_shell = out_sh;
        c.pos_solid = pos_sol;
        c.vol = std::abs(v);
        c.sample_pt = sample;
        entries.push_back(c);
    }

    if (entries.empty()) {
        if (out_outer_solid_count != nullptr) {
            *out_outer_solid_count = 0;
        }
        return TopoDS_Shape();
    }

    if (entries.size() == 1) {
        if (out_outer_solid_count != nullptr) {
            *out_outer_solid_count = 1;
        }
        return entries[0].pos_solid;
    }

    std::sort(entries.begin(), entries.end(), [](const ShellCandidate& a, const ShellCandidate& b) {
        return a.vol > b.vol;
    });

    std::vector<TopoDS_Solid> outer_bodies;
    for (size_t i = 0; i < entries.size(); ++i) {
        int depth = 0;
        int immediate_parent = -1;
        for (size_t j = 0; j < i; ++j) {
            if (entries[j].vol <= entries[i].vol * (1.0 + 1e-6)) {
                continue;
            }
            try {
                BRepClass3d_SolidClassifier cls(entries[j].pos_solid, entries[i].sample_pt, 1e-4);
                if (cls.State() == TopAbs_IN) {
                    depth++;
                    immediate_parent = static_cast<int>(j);
                }
            } catch (const Standard_Failure&) {
            }
        }
        entries[i].depth = depth;
        entries[i].parent_idx = immediate_parent;

        if ((depth % 2) == 0 || immediate_parent < 0) {
            TopoDS_Solid body;
            bb.MakeSolid(body);
            bb.Add(body, entries[i].outward_shell);
            entries[i].body_idx = outer_bodies.size();
            outer_bodies.push_back(body);
        } else {
            // Find the smallest enclosing positive-matter ancestor (even depth).
            int enc = immediate_parent;
            if ((entries[static_cast<size_t>(enc)].depth % 2) != 0) {
                for (int k = immediate_parent; k >= 0; --k) {
                    if ((entries[static_cast<size_t>(k)].depth % 2) == 0 &&
                        entries[static_cast<size_t>(k)].depth == depth - 1) {
                        try {
                            BRepClass3d_SolidClassifier cls(
                                entries[static_cast<size_t>(k)].pos_solid,
                                entries[i].sample_pt,
                                1e-4);
                            if (cls.State() == TopAbs_IN) {
                                enc = k;
                                break;
                            }
                        } catch (const Standard_Failure&) {
                        }
                    }
                }
            }
            size_t target_body = entries[static_cast<size_t>(enc)].body_idx;
            TopoDS_Shell void_shell = TopoDS::Shell(entries[i].outward_shell.Reversed());
            bb.Add(outer_bodies[target_body], void_shell);
        }
    }

    if (out_outer_solid_count != nullptr) {
        *out_outer_solid_count = static_cast<int>(outer_bodies.size());
    }
    if (outer_bodies.size() == 1) {
        return outer_bodies[0];
    }
    TopoDS_Compound comp;
    bb.MakeCompound(comp);
    for (const TopoDS_Solid& sol : outer_bodies) {
        bb.Add(comp, sol);
    }
    return comp;
}

std::unique_ptr<ShapeHandle> knit_sew_shape(
    const ShapeHandle& shape,
    double tolerance_mm) {
    OcctScopedLock lock(g_occt_kernel_mutex, "SurfaceKnit");
    if (shape.shape.IsNull()) {
        throw std::runtime_error("E_NULL_SHAPE|SurfaceKnit: Quellgeometrie ist leer");
    }
    if (!std::isfinite(tolerance_mm) || tolerance_mm < 1e-6 || tolerance_mm > 10.0) {
        throw std::runtime_error(
            "E_INVALID_INPUT|SurfaceKnit tolerance_mm must be finite and in [1e-6, 10.0]");
    }
    try {
        BRepBuilderAPI_Copy copy(shape.shape, Standard_True);
        TopoDS_Shape src = (copy.IsDone() && !copy.Shape().IsNull()) ? copy.Shape() : shape.shape;
        BRepBuilderAPI_Sewing sewer(tolerance_mm);
        sewer.SetTolerance(tolerance_mm);
        sewer.SetMinTolerance(tolerance_mm * 0.1);
        sewer.SetMaxTolerance(tolerance_mm * 10.0);
        for (TopExp_Explorer fexp(src, TopAbs_FACE); fexp.More(); fexp.Next()) {
            sewer.Add(fexp.Current());
        }
        sewer.Perform();
        TopoDS_Shape sewed = sewer.SewedShape();
        if (sewed.IsNull()) {
            throw std::runtime_error("E_OPERATION_FAILED|SurfaceKnit: BRepBuilderAPI_Sewing produced null shape");
        }
        std::vector<TopoDS_Shell> closed_shells;
        for (TopExp_Explorer sexp(sewed, TopAbs_SHELL); sexp.More(); sexp.Next()) {
            TopoDS_Shell sh = TopoDS::Shell(sexp.Current());
            if (BRep_Tool::IsClosed(sh)) {
                closed_shells.push_back(sh);
            } else {
                BRepCheck_Analyzer chk(sh);
                BRepBuilderAPI_MakeSolid ms(sh);
                if (chk.IsValid() && ms.IsDone() && !ms.Solid().IsNull()) {
                    closed_shells.push_back(sh);
                }
            }
        }
        int solid_count = 0;
        TopoDS_Shape assembled = assemble_solids_with_cavities(closed_shells, &solid_count);
        TopoDS_Shape candidate = (solid_count >= 1 && !assembled.IsNull()) ? assembled : sewed;
        return finalize_solid(candidate, "SurfaceKnit");
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(
            std::string("E_OPERATION_FAILED|OCCT SurfaceKnit error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in knit_sew_shape");
    }
}

std::unique_ptr<ShapeHandle> make_ruled_surface_solid(
    rust::Slice<const double> loop_a_xyz,
    rust::Slice<const double> loop_b_xyz,
    double thickness_mm) {
    OcctScopedLock lock(g_occt_kernel_mutex, "RuledSurface");
    if (loop_a_xyz.size() < 9 || (loop_a_xyz.size() % 3) != 0 ||
        loop_b_xyz.size() < 9 || (loop_b_xyz.size() % 3) != 0) {
        throw std::runtime_error(
            "E_INVALID_INPUT|RuledSurface requires at least 3 3D points per profile loop");
    }
    if (!std::isfinite(thickness_mm) || thickness_mm < 0.0 || thickness_mm > 500.0) {
        throw std::runtime_error(
            "E_INVALID_INPUT|RuledSurface thickness_mm must be finite and in [0.0, 500.0]");
    }
    auto build_wire = [](rust::Slice<const double> flat) -> TopoDS_Wire {
        const size_t n = flat.size() / 3;
        std::vector<gp_Pnt> pts;
        pts.reserve(n);
        for (size_t i = 0; i < n; ++i) {
            double x = flat[3 * i];
            double y = flat[3 * i + 1];
            double z = flat[3 * i + 2];
            if (!is_valid_coord(x) || !is_valid_coord(y) || !is_valid_coord(z)) {
                throw std::runtime_error("E_INVALID_INPUT|RuledSurface contains non-finite coordinates");
            }
            gp_Pnt p(x, y, z);
            if (pts.empty() || pts.back().Distance(p) > 1e-5) {
                pts.push_back(p);
            }
        }
        while (pts.size() >= 2 && pts.front().Distance(pts.back()) <= 1e-5) {
            pts.pop_back();
        }
        if (pts.size() < 3) {
            throw std::runtime_error("E_INVALID_INPUT|RuledSurface loop has fewer than 3 distinct points");
        }
        BRepBuilderAPI_MakePolygon poly;
        for (const gp_Pnt& p : pts) {
            poly.Add(p);
        }
        poly.Close();
        if (!poly.IsDone()) {
            throw std::runtime_error("E_OPERATION_FAILED|RuledSurface polygon wire creation failed");
        }
        return poly.Wire();
    };
    try {
        TopoDS_Wire wa = build_wire(loop_a_xyz);
        TopoDS_Wire wb = build_wire(loop_b_xyz);
        BRepOffsetAPI_ThruSections ruled_solid(Standard_True, Standard_True, 1e-5);
        ruled_solid.AddWire(wa);
        ruled_solid.AddWire(wb);
        ruled_solid.CheckCompatibility(Standard_True);
        ruled_solid.Build();
        if (!ruled_solid.IsDone() || ruled_solid.Shape().IsNull()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT RuledSurface ThruSections failed");
        }
        TopoDS_Shape base_solid = ruled_solid.Shape();
        if (thickness_mm > 1e-4) {
            TopTools_ListOfShape cap_faces;
            for (TopExp_Explorer exp(ruled_solid.FirstShape(), TopAbs_FACE); exp.More(); exp.Next()) {
                cap_faces.Append(exp.Current());
            }
            for (TopExp_Explorer exp(ruled_solid.LastShape(), TopAbs_FACE); exp.More(); exp.Next()) {
                cap_faces.Append(exp.Current());
            }
            if (cap_faces.IsEmpty()) {
                throw std::runtime_error(
                    "E_OPERATION_FAILED|OCCT RuledSurface could not identify end-cap faces for shelling");
            }
            const double base_v = std::abs(shape_volume(base_solid));
            const double ruled_offset_tol = compute_shell_offset_tol(thickness_mm);
            BRepOffsetAPI_MakeThickSolid sheller;
            sheller.MakeThickSolidByJoin(base_solid, cap_faces, -thickness_mm, ruled_offset_tol);
            if (!sheller.IsDone() || sheller.Shape().IsNull()) {
                throw std::runtime_error(
                    "E_OPERATION_FAILED|OCCT RuledSurface MakeThickSolid failed — try smaller thickness");
            }
            auto ruled_res = finalize_solid(sheller.Shape(), "RuledSurfaceShell");
            const double sh_v = std::abs(shape_volume(ruled_res->shape));
            if (base_v > 1e-9 &&
                (!std::isfinite(sh_v) || sh_v <= 0.0 || sh_v >= base_v * (1.0 - 1e-7))) {
                throw std::runtime_error(
                    "E_OPERATION_FAILED|OCCT RuledSurfaceShell produced inverted or non-hollow volume");
            }
            return ruled_res;
        }
        Handle(BRepTools_History) fix_hist;
        auto res = finalize_solid(base_solid, "RuledSurfaceSolid", &fix_hist);
        std::vector<TopoDS_Wire> wires = {wa, wb};
        attach_loft_history(*res, ruled_solid, wires, fix_hist);
        return res;
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(
            std::string("E_OPERATION_FAILED|OCCT RuledSurface error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in make_ruled_surface_solid");
    }
}

std::unique_ptr<ShapeHandle> trim_solid_by_plane(
    const ShapeHandle& shape,
    double ox, double oy, double oz,
    double nx, double ny, double nz) {
    OcctScopedLock lock(g_occt_kernel_mutex, "TrimSolidByPlane");
    if (shape.shape.IsNull()) {
        throw std::runtime_error("E_NULL_SHAPE|SurfaceTrim: Quellgeometrie ist leer");
    }
    if (!is_valid_coord(ox) || !is_valid_coord(oy) || !is_valid_coord(oz) ||
        !is_valid_dir(nx, ny, nz)) {
        throw std::runtime_error("E_INVALID_INPUT|SurfaceTrim plane parameters must be finite and normal non-zero");
    }
    double nlen = std::sqrt(nx * nx + ny * ny + nz * nz);
    try {
        gp_Dir keep_dir(nx / nlen, ny / nlen, nz / nlen);
        gp_Dir cut_dir(-nx / nlen, -ny / nlen, -nz / nlen);
        gp_Pnt origin(ox, oy, oz);

        Bnd_Box bbox;
        BRepBndLib::Add(shape.shape, bbox);
        double xmin = -100.0, ymin = -100.0, zmin = -100.0;
        double xmax = 100.0, ymax = 100.0, zmax = 100.0;
        if (!bbox.IsVoid()) {
            bbox.Get(xmin, ymin, zmin, xmax, ymax, zmax);
        }
        double cx = 0.5 * (xmin + xmax);
        double cy = 0.5 * (ymin + ymax);
        double cz = 0.5 * (zmin + zmax);
        double diag = std::sqrt(
            (xmax - xmin) * (xmax - xmin) +
            (ymax - ymin) * (ymax - ymin) +
            (zmax - zmin) * (zmax - zmin));
        double dist_to_plane = std::abs(gp_Vec(origin, gp_Pnt(cx, cy, cz)).Dot(gp_Vec(keep_dir)));
        double span = std::max(500.0, (diag + dist_to_plane) * 4.0);

        // Project bbox center onto the trim plane so the cutting half-space box always covers the solid
        gp_Vec rel(origin, gp_Pnt(cx, cy, cz));
        double signed_d = rel.Dot(gp_Vec(keep_dir));
        gp_Pnt plane_center(
            cx - signed_d * keep_dir.X(),
            cy - signed_d * keep_dir.Y(),
            cz - signed_d * keep_dir.Z());

        // Construct orthonormal basis (u, v) on the trim plane
        gp_Dir ref_up = (std::abs(cut_dir.Z()) < 0.9) ? gp_Dir(0.0, 0.0, 1.0) : gp_Dir(1.0, 0.0, 0.0);
        gp_Dir u_dir = ref_up.Crossed(cut_dir);
        gp_Dir v_dir = cut_dir.Crossed(u_dir);

        // Build half-space cutting box extending in the `cut_dir` (-keep_dir) side of the plane
        gp_Pnt box_corner(
            plane_center.X() - span * u_dir.X() - span * v_dir.X(),
            plane_center.Y() - span * u_dir.Y() - span * v_dir.Y(),
            plane_center.Z() - span * u_dir.Z() - span * v_dir.Z());
        gp_Ax2 box_ax(box_corner, cut_dir, u_dir);
        TopoDS_Shape cut_box = BRepPrimAPI_MakeBox(box_ax, 2.0 * span, 2.0 * span, span).Shape();

        return run_boolean_with_healing<BRepAlgoAPI_Cut>(shape.shape, cut_box, "SurfaceTrim");
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(
            std::string("E_OPERATION_FAILED|OCCT SurfaceTrim error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in trim_solid_by_plane");
    }
}

std::unique_ptr<ShapeHandle> extend_face_solid(
    const ShapeHandle& shape,
    uint32_t face_id,
    double distance_mm) {
    OcctScopedLock lock(g_occt_kernel_mutex, "ExtendFace");
    if (shape.shape.IsNull()) {
        throw std::runtime_error("E_NULL_SHAPE|SurfaceExtend: Quellgeometrie ist leer");
    }
    if (!std::isfinite(distance_mm) || distance_mm < 0.05 || distance_mm > 5000.0) {
        throw std::runtime_error(
            "E_INVALID_INPUT|SurfaceExtend distance_mm must be finite and in [0.05, 5000.0]");
    }
    try {
        TopTools_IndexedMapOfShape face_map;
        TopExp::MapShapes(shape.shape, TopAbs_FACE, face_map);
        if (face_id < 1 || face_id > static_cast<uint32_t>(face_map.Extent())) {
            throw std::runtime_error(
                "E_INVALID_INPUT|SurfaceExtend face_id out of range (" + std::to_string(face_id) +
                " / " + std::to_string(face_map.Extent()) + ")");
        }
        TopoDS_Face face = TopoDS::Face(face_map.FindKey(static_cast<int>(face_id)));

        // Compute robust outward face normal (exact plane normal or UV-grid mean normal for curved faces)
        BRepAdaptor_Surface surf(face, Standard_True);
        gp_Vec ext_dir(0.0, 0.0, 1.0);
        if (surf.GetType() == GeomAbs_Plane) {
            gp_Dir fn = planar_face_outward_normal(face, surf);
            ext_dir = gp_Vec(fn);
        } else {
            double umin = 0.0, umax = 0.0, vmin = 0.0, vmax = 0.0;
            BRepTools::UVBounds(face, umin, umax, vmin, vmax);
            gp_Vec sum_n(0.0, 0.0, 0.0);
            if (std::isfinite(umin) && std::isfinite(umax) &&
                std::isfinite(vmin) && std::isfinite(vmax) &&
                (umax - umin) > 1e-9 && (vmax - vmin) > 1e-9) {
                for (int iu = 1; iu <= 4; ++iu) {
                    double u = umin + (umax - umin) * (static_cast<double>(iu) / 5.0);
                    for (int iv = 1; iv <= 4; ++iv) {
                        double v = vmin + (vmax - vmin) * (static_cast<double>(iv) / 5.0);
                        gp_Pnt p;
                        gp_Vec du, dv;
                        surf.D1(u, v, p, du, dv);
                        gp_Vec n_uv = du.Crossed(dv);
                        if (face.Orientation() == TopAbs_REVERSED) {
                            n_uv.Reverse();
                        }
                        double m = n_uv.Magnitude();
                        if (std::isfinite(m) && m > 1e-12) {
                            sum_n += n_uv * (1.0 / m);
                        }
                    }
                }
            }
            if (sum_n.Magnitude() < 1e-6) {
                throw std::runtime_error(
                    "E_OPERATION_FAILED|SurfaceExtend could not determine outward normal of face");
            }
            ext_dir = sum_n.Normalized();
        }

        // Slight inward overlap (0.01 mm) guarantees clean coplanar boolean fuse with parent solid
        double overlap = std::min(0.01, distance_mm * 0.1);
        gp_Trsf shift;
        shift.SetTranslation(ext_dir * (-overlap));
        BRepBuilderAPI_Transform xf(face, shift, Standard_True);
        if (!xf.IsDone() || xf.Shape().IsNull()) {
            throw std::runtime_error("E_OPERATION_FAILED|SurfaceExtend face shift transform failed");
        }
        BRepPrimAPI_MakePrism prism(xf.Shape(), ext_dir * (distance_mm + overlap), Standard_True);
        prism.Build();
        if (!prism.IsDone() || prism.Shape().IsNull()) {
            throw std::runtime_error("E_OPERATION_FAILED|SurfaceExtend MakePrism failed");
        }
        TopoDS_Shape prism_solid = prism.Shape();
        if (shape_volume(prism_solid) < 0.0) {
            prism_solid.Reverse();
        }
        auto res = run_boolean_with_healing<BRepAlgoAPI_Fuse>(shape.shape, prism_solid, "SurfaceExtend");
        remap_shifted_face_history(*res, face_id, face);
        return res;
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(
            std::string("E_OPERATION_FAILED|OCCT SurfaceExtend error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in extend_face_solid");
    }
}

std::unique_ptr<ShapeHandle> make_g2_boundary_patch(
    rust::Slice<const double> boundary_xyz,
    rust::Slice<const double> guide_xyz,
    double thickness_mm) {
    OcctScopedLock lock(g_occt_kernel_mutex, "BoundaryPatchG2");
    if (boundary_xyz.size() < 9 || (boundary_xyz.size() % 3) != 0) {
        throw std::runtime_error(
            "E_INVALID_INPUT|BoundaryPatchG2 requires at least 3 3D boundary points");
    }
    if ((guide_xyz.size() % 3) != 0) {
        throw std::runtime_error(
            "E_INVALID_INPUT|BoundaryPatchG2 guide_xyz length must be a multiple of 3");
    }
    if (!std::isfinite(thickness_mm) || thickness_mm < 0.05 || thickness_mm > 500.0) {
        throw std::runtime_error(
            "E_INVALID_INPUT|BoundaryPatchG2 thickness_mm must be finite and in [0.05, 500.0]");
    }
    try {
        std::vector<gp_Pnt> pts;
        const size_t n_b = boundary_xyz.size() / 3;
        pts.reserve(n_b);
        for (size_t i = 0; i < n_b; ++i) {
            double x = boundary_xyz[3 * i];
            double y = boundary_xyz[3 * i + 1];
            double z = boundary_xyz[3 * i + 2];
            if (!is_valid_coord(x) || !is_valid_coord(y) || !is_valid_coord(z)) {
                throw std::runtime_error(
                    "E_INVALID_INPUT|BoundaryPatchG2 boundary contains non-finite coordinates");
            }
            gp_Pnt p(x, y, z);
            if (pts.empty() || pts.back().Distance(p) > 1e-5) {
                pts.push_back(p);
            }
        }
        while (pts.size() > 1 && pts.front().Distance(pts.back()) <= 1e-5) {
            pts.pop_back();
        }
        if (pts.size() < 3) {
            throw std::runtime_error(
                "E_INVALID_INPUT|BoundaryPatchG2 requires at least 3 distinct boundary points");
        }

        std::vector<gp_Pnt> guides;
        const size_t n_g = guide_xyz.size() / 3;
        guides.reserve(n_g);
        for (size_t i = 0; i < n_g; ++i) {
            double x = guide_xyz[3 * i];
            double y = guide_xyz[3 * i + 1];
            double z = guide_xyz[3 * i + 2];
            if (!is_valid_coord(x) || !is_valid_coord(y) || !is_valid_coord(z)) {
                throw std::runtime_error(
                    "E_INVALID_INPUT|BoundaryPatchG2 guide contains non-finite coordinates");
            }
            guides.emplace_back(x, y, z);
        }

        if (guides.empty()) {
            return make_fill_boundary_patch(boundary_xyz, thickness_mm);
        }

        // Compute Newell reference normal
        double nx = 0.0, ny = 0.0, nz = 0.0;
        for (size_t i = 0; i < pts.size(); ++i) {
            const gp_Pnt& a = pts[i];
            const gp_Pnt& b = pts[(i + 1) % pts.size()];
            nx += (a.Y() - b.Y()) * (a.Z() + b.Z());
            ny += (a.Z() - b.Z()) * (a.X() + b.X());
            nz += (a.X() - b.X()) * (a.Y() + b.Y());
        }
        gp_Vec ref_normal(nx, ny, nz);
        if (ref_normal.Magnitude() < 1e-6) {
            ref_normal = gp_Vec(0.0, 0.0, 1.0);
        } else {
            ref_normal.Normalize();
        }

        // Higher-order plate energy BRepOffsetAPI_MakeFilling with interior G2/dome point guides
        BRepOffsetAPI_MakeFilling filler(
            4, 18, 3, Standard_False, 1e-4, 1e-3, 0.01, 0.1, 8, 9);
        for (size_t i = 0; i < pts.size(); ++i) {
            const gp_Pnt& a = pts[i];
            const gp_Pnt& b = pts[(i + 1) % pts.size()];
            BRepBuilderAPI_MakeEdge mk_edge(a, b);
            if (!mk_edge.IsDone()) {
                throw std::runtime_error("E_OPERATION_FAILED|BoundaryPatchG2 MakeEdge failed");
            }
            filler.Add(mk_edge.Edge(), GeomAbs_C0, Standard_True);
        }
        for (const auto& g : guides) {
            filler.Add(g);
        }
        filler.Build();
        if (!filler.IsDone() || filler.Shape().IsNull()) {
            throw std::runtime_error("E_OPERATION_FAILED|BoundaryPatchG2 MakeFilling failed");
        }
        TopoDS_Shape filled_shape = filler.Shape();
        TopoDS_Face patch_face;
        if (filled_shape.ShapeType() == TopAbs_FACE) {
            patch_face = TopoDS::Face(filled_shape);
        } else {
            TopExp_Explorer fexp(filled_shape, TopAbs_FACE);
            if (!fexp.More()) {
                throw std::runtime_error("E_OPERATION_FAILED|BoundaryPatchG2 produced no face");
            }
            patch_face = TopoDS::Face(fexp.Current());
        }

        BRepAdaptor_Surface surf(patch_face, Standard_True);
        double umin = 0.0, umax = 0.0, vmin = 0.0, vmax = 0.0;
        BRepTools::UVBounds(patch_face, umin, umax, vmin, vmax);
        gp_Vec sum_n(0.0, 0.0, 0.0);
        if (std::isfinite(umin) && std::isfinite(umax) &&
            std::isfinite(vmin) && std::isfinite(vmax) &&
            (umax - umin) > 1e-9 && (vmax - vmin) > 1e-9) {
            for (int iu = 1; iu <= 5; ++iu) {
                double u = umin + (umax - umin) * (static_cast<double>(iu) / 6.0);
                for (int iv = 1; iv <= 5; ++iv) {
                    double v = vmin + (vmax - vmin) * (static_cast<double>(iv) / 6.0);
                    gp_Pnt p;
                    gp_Vec du, dv;
                    surf.D1(u, v, p, du, dv);
                    gp_Vec n_uv = du.Crossed(dv);
                    if (patch_face.Orientation() == TopAbs_REVERSED) {
                        n_uv.Reverse();
                    }
                    double m = n_uv.Magnitude();
                    if (std::isfinite(m) && m > 1e-12) {
                        sum_n += n_uv * (1.0 / m);
                    }
                }
            }
        }
        gp_Vec mean_normal = (sum_n.Magnitude() > 1e-6) ? sum_n : ref_normal;
        mean_normal.Normalize();

        BRepPrimAPI_MakePrism prism(patch_face, mean_normal * thickness_mm, Standard_True);
        prism.Build();
        if (!prism.IsDone() || prism.Shape().IsNull()) {
            throw std::runtime_error("E_OPERATION_FAILED|BoundaryPatchG2 MakePrism failed");
        }
        return finalize_solid(prism.Shape(), "BoundaryPatchG2");
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(
            std::string("E_OPERATION_FAILED|OCCT BoundaryPatchG2 error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in make_g2_boundary_patch");
    }
}

static TopoDS_Face bake_face_location_to_identity(const TopoDS_Face& raw_face) {
    if (raw_face.IsNull()) {
        return raw_face;
    }
    const TopLoc_Location loc = raw_face.Location();
    if (loc.IsIdentity()) {
        BRepBuilderAPI_Copy cp(raw_face, Standard_True, Standard_False);
        if (cp.IsDone() && !cp.Shape().IsNull() && cp.Shape().ShapeType() == TopAbs_FACE) {
            return TopoDS::Face(cp.Shape());
        }
        return raw_face;
    }
    TopoDS_Face unlocated = TopoDS::Face(raw_face.Located(TopLoc_Location()));
    BRepBuilderAPI_Transform bake(unlocated, loc.Transformation(), Standard_True);
    if (bake.IsDone() && !bake.Shape().IsNull() && bake.Shape().ShapeType() == TopAbs_FACE) {
        return TopoDS::Face(bake.Shape());
    }
    return raw_face;
}

static std::vector<gp_Pnt> discretize_edge_f64(
    const TopoDS_Edge& edge,
    bool reverse_order,
    double max_deflection_mm) {
    BRepAdaptor_Curve curve(edge);
    const double u0 = curve.FirstParameter();
    const double u1 = curve.LastParameter();
    if (!std::isfinite(u0) || !std::isfinite(u1) || std::abs(u1 - u0) <= 1e-12) {
        throw std::runtime_error("E_INVALID_INPUT|Edge has degenerate or non-finite parameter range");
    }

    std::vector<gp_Pnt> pts;
    const GeomAbs_CurveType ctype = curve.GetType();
    if (ctype == GeomAbs_Line) {
        pts.push_back(curve.Value(u0));
        pts.push_back(curve.Value(u1));
    } else {
        const double defl = std::clamp(max_deflection_mm, 1e-3, 10.0);
        const gp_Pnt p_first = curve.Value(u0);
        const gp_Pnt p_last = curve.Value(u1);
        const bool is_closed_curve = p_first.Distance(p_last) <= 1e-4;
        const size_t min_pts = is_closed_curve ? 17 : 5;
        const size_t max_pts = 49;

        GCPnts_UniformDeflection disc(curve, defl, u0, u1, Standard_True);
        if (disc.IsDone() && disc.NbPoints() >= 2) {
            const int n_raw = disc.NbPoints();
            if (static_cast<size_t>(n_raw) >= min_pts && static_cast<size_t>(n_raw) <= max_pts) {
                pts.reserve(static_cast<size_t>(n_raw));
                for (int k = 1; k <= n_raw; ++k) {
                    pts.push_back(curve.Value(disc.Parameter(k)));
                }
            } else {
                const size_t n_target = std::clamp(static_cast<size_t>(n_raw), min_pts, max_pts);
                pts.reserve(n_target);
                for (size_t k = 0; k < n_target; ++k) {
                    const double t = static_cast<double>(k) / static_cast<double>(n_target - 1);
                    pts.push_back(curve.Value(u0 + t * (u1 - u0)));
                }
            }
        } else {
            const size_t n_target = is_closed_curve ? 25 : 9;
            pts.reserve(n_target);
            for (size_t k = 0; k < n_target; ++k) {
                const double t = static_cast<double>(k) / static_cast<double>(n_target - 1);
                pts.push_back(curve.Value(u0 + t * (u1 - u0)));
            }
        }
    }

    for (const auto& p : pts) {
        if (!is_valid_coord(p.X()) || !is_valid_coord(p.Y()) || !is_valid_coord(p.Z())) {
            throw std::runtime_error("E_OPERATION_FAILED|Discretized edge contains non-finite coordinates");
        }
    }
    if (reverse_order) {
        std::reverse(pts.begin(), pts.end());
    }
    return pts;
}

rust::Vec<double> extract_face_outer_boundary_f64(
    const ShapeHandle& shape,
    uint32_t face_id,
    double max_deflection_mm) {
    OcctScopedLock lock(g_occt_kernel_mutex, "ExtractFaceOuterBoundaryF64");
    if (shape.shape.IsNull()) {
        throw std::runtime_error("E_NULL_SHAPE|FaceOuterBoundary: Quellgeometrie ist leer");
    }
    if (!std::isfinite(max_deflection_mm) || max_deflection_mm <= 0.0 || max_deflection_mm > 100.0) {
        throw std::runtime_error(
            "E_INVALID_INPUT|FaceOuterBoundary max_deflection_mm must be finite and in (0, 100]");
    }
    try {
        TopTools_IndexedMapOfShape face_map;
        TopExp::MapShapes(shape.shape, TopAbs_FACE, face_map);
        if (face_id < 1 || face_id > static_cast<uint32_t>(face_map.Extent())) {
            throw std::runtime_error(
                "E_INVALID_INPUT|FaceOuterBoundary face_id out of range (" +
                std::to_string(face_id) + " / " + std::to_string(face_map.Extent()) + ")");
        }
        TopoDS_Face raw_face = TopoDS::Face(face_map.FindKey(static_cast<int>(face_id)));
        TopoDS_Face face = bake_face_location_to_identity(raw_face);
        TopoDS_Wire outer_wire = BRepTools::OuterWire(face);
        if (outer_wire.IsNull()) {
            throw std::runtime_error(
                "E_OPERATION_FAILED|FaceOuterBoundary: Flaeche besitzt keinen aeusseren Wire");
        }

        size_t total_non_degen = 0;
        double max_edge_tol = 1e-4;
        for (TopExp_Explorer eexp(outer_wire, TopAbs_EDGE); eexp.More(); eexp.Next()) {
            const TopoDS_Edge& te = TopoDS::Edge(eexp.Current());
            if (!BRep_Tool::Degenerated(te)) {
                ++total_non_degen;
                double t = BRep_Tool::Tolerance(te);
                if (std::isfinite(t) && t > max_edge_tol) {
                    max_edge_tol = t;
                }
            }
        }
        if (total_non_degen == 0) {
            throw std::runtime_error(
                "E_OPERATION_FAILED|FaceOuterBoundary: Aeusserer Wire enthaelt nur degenerierte Kanten");
        }

        const double gap_tol = std::max(1e-2, 4.0 * max_edge_tol);
        std::vector<gp_Pnt> loop_pts;
        size_t visited_non_degen = 0;
        bool has_prev_end = false;
        gp_Pnt prev_end(0.0, 0.0, 0.0);
        gp_Pnt first_start(0.0, 0.0, 0.0);

        for (BRepTools_WireExplorer wexp(outer_wire, face); wexp.More(); wexp.Next()) {
            const TopoDS_Edge& edge = wexp.Current();
            if (BRep_Tool::Degenerated(edge)) {
                continue;
            }
            const bool rev = (wexp.Orientation() == TopAbs_REVERSED);
            std::vector<gp_Pnt> seg = discretize_edge_f64(edge, rev, max_deflection_mm);
            if (seg.size() < 2) {
                throw std::runtime_error(
                    "E_OPERATION_FAILED|FaceOuterBoundary: Kante ergab weniger als 2 Punkte");
            }
            if (!has_prev_end) {
                first_start = seg.front();
            } else {
                const double d_fwd = prev_end.Distance(seg.front());
                const double d_rev = prev_end.Distance(seg.back());
                if (d_fwd > gap_tol && d_rev <= gap_tol) {
                    std::reverse(seg.begin(), seg.end());
                } else if (d_fwd > gap_tol) {
                    throw std::runtime_error(
                        "E_OPERATION_FAILED|FaceOuterBoundary: Aeusserer Wire ist nicht zusammenhaengend (Luecke " +
                        std::to_string(d_fwd) + " mm)");
                }
            }
            prev_end = seg.back();
            has_prev_end = true;
            ++visited_non_degen;
            for (const auto& p : seg) {
                if (loop_pts.empty() || loop_pts.back().Distance(p) > 1e-6) {
                    loop_pts.push_back(p);
                }
            }
        }

        if (visited_non_degen != total_non_degen) {
            throw std::runtime_error(
                "E_OPERATION_FAILED|FaceOuterBoundary: Aeusserer Wire unvollstaendig oder verzweigt (" +
                std::to_string(visited_non_degen) + "/" + std::to_string(total_non_degen) + " Kanten)");
        }
        if (!has_prev_end || prev_end.Distance(first_start) > gap_tol) {
            throw std::runtime_error(
                "E_OPERATION_FAILED|FaceOuterBoundary: Aeusserer Wire ist offen (Start-Ende-Abstand " +
                std::to_string(has_prev_end ? prev_end.Distance(first_start) : -1.0) + " mm)");
        }
        while (loop_pts.size() > 1 && loop_pts.front().Distance(loop_pts.back()) <= 1e-5) {
            loop_pts.pop_back();
        }
        if (loop_pts.size() < 3) {
            throw std::runtime_error(
                "E_OPERATION_FAILED|FaceOuterBoundary: Degenerierte Flaechenkontur (< 3 distinkte Punkte)");
        }
        double perimeter = 0.0;
        for (size_t i = 0; i < loop_pts.size(); ++i) {
            perimeter += loop_pts[i].Distance(loop_pts[(i + 1) % loop_pts.size()]);
        }
        if (!std::isfinite(perimeter) || perimeter < 1e-4) {
            throw std::runtime_error(
                "E_OPERATION_FAILED|FaceOuterBoundary: Degenerierter Umfang (< 1e-4 mm)");
        }

        rust::Vec<double> flat;
        flat.reserve(loop_pts.size() * 3);
        for (const auto& p : loop_pts) {
            flat.push_back(p.X());
            flat.push_back(p.Y());
            flat.push_back(p.Z());
        }
        return flat;
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(
            std::string("E_OPERATION_FAILED|OCCT FaceOuterBoundary error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in extract_face_outer_boundary_f64");
    }
}

rust::Vec<double> extract_ordered_edge_chain_f64(
    const ShapeHandle& shape,
    rust::Slice<const uint32_t> edge_ids,
    bool require_closed,
    double tol_mm) {
    OcctScopedLock lock(g_occt_kernel_mutex, "ExtractOrderedEdgeChainF64");
    if (shape.shape.IsNull()) {
        throw std::runtime_error("E_NULL_SHAPE|EdgeChain: Quellgeometrie ist leer");
    }
    if (edge_ids.empty()) {
        throw std::runtime_error("E_INVALID_INPUT|EdgeChain erfordert mindestens eine Kanten-ID");
    }
    if (!std::isfinite(tol_mm) || tol_mm <= 0.0 || tol_mm > 50.0) {
        throw std::runtime_error(
            "E_INVALID_INPUT|EdgeChain tol_mm muss endlich und in (0, 50] mm liegen");
    }
    try {
        TopTools_IndexedMapOfShape edge_map;
        TopExp::MapShapes(shape.shape, TopAbs_EDGE, edge_map);
        const uint32_t n_map = static_cast<uint32_t>(edge_map.Extent());

        std::set<uint32_t> seen_ids;
        struct EdgePoly {
            uint32_t id = 0;
            std::vector<gp_Pnt> pts;
            double length = 0.0;
        };
        std::vector<EdgePoly> edges;
        edges.reserve(edge_ids.size());

        const double disc_defl = std::clamp(std::min(0.05, tol_mm * 0.5), 0.005, 0.05);
        for (uint32_t eid : edge_ids) {
            if (eid < 1 || eid > n_map) {
                throw std::runtime_error(
                    "E_INVALID_INPUT|EdgeChain: Kanten-ID #" + std::to_string(eid) +
                    " nicht im Koerper gefunden (1.." + std::to_string(n_map) + ")");
            }
            if (!seen_ids.insert(eid).second) {
                throw std::runtime_error(
                    "E_INVALID_INPUT|EdgeChain: Doppelte Kanten-ID #" + std::to_string(eid) + " abgelehnt");
            }
            TopoDS_Edge te = TopoDS::Edge(edge_map.FindKey(static_cast<int>(eid)));
            if (BRep_Tool::Degenerated(te)) {
                throw std::runtime_error(
                    "E_INVALID_INPUT|EdgeChain: Kante #" + std::to_string(eid) + " ist degeneriert");
            }
            EdgePoly ep;
            ep.id = eid;
            ep.pts = discretize_edge_f64(te, false, disc_defl);
            for (size_t k = 0; k + 1 < ep.pts.size(); ++k) {
                ep.length += ep.pts[k].Distance(ep.pts[k + 1]);
            }
            if (!std::isfinite(ep.length) || ep.length < 1e-6) {
                throw std::runtime_error(
                    "E_INVALID_INPUT|EdgeChain: Kante #" + std::to_string(eid) + " hat Laenge ~0");
            }
            edges.push_back(std::move(ep));
        }

        const size_t m = edges.size();
        std::vector<gp_Pnt> ordered_pts;
        if (m == 1) {
            const auto& pts = edges[0].pts;
            const double end_gap = pts.front().Distance(pts.back());
            const bool is_closed = (end_gap <= tol_mm);
            if (require_closed && !is_closed) {
                throw std::runtime_error(
                    "E_INVALID_INPUT|EdgeChain ist offen (Start-Ende-Abstand " +
                    std::to_string(end_gap) + " mm > Toleranz " + std::to_string(tol_mm) + " mm)");
            }
            for (const auto& p : pts) {
                if (ordered_pts.empty() || ordered_pts.back().Distance(p) > 1e-6) {
                    ordered_pts.push_back(p);
                }
            }
            if (is_closed) {
                while (ordered_pts.size() > 1 &&
                       ordered_pts.front().Distance(ordered_pts.back()) <= 1e-5) {
                    ordered_pts.pop_back();
                }
                if (ordered_pts.size() < 3) {
                    throw std::runtime_error(
                        "E_INVALID_INPUT|EdgeChain: Geschlossene Kante ergab < 3 distinkte Punkte");
                }
            } else if (ordered_pts.size() < 2) {
                throw std::runtime_error(
                    "E_INVALID_INPUT|EdgeChain: Offene Kante ergab < 2 distinkte Punkte");
            }
        } else {
            // Multiple edges: build endpoint node graph under exact tol_mm clustering.
            struct NodeCluster {
                gp_Pnt rep;
                std::vector<std::pair<size_t, int>> incidences; // (edge_idx, end: 0=start, 1=end)
            };
            std::vector<NodeCluster> nodes;
            std::vector<std::pair<size_t, size_t>> edge_nodes(m, {0, 0});

            auto assign_node = [&](const gp_Pnt& p, size_t eidx, int end_idx) -> size_t {
                std::vector<size_t> hits;
                for (size_t ni = 0; ni < nodes.size(); ++ni) {
                    if (nodes[ni].rep.Distance(p) <= tol_mm) {
                        hits.push_back(ni);
                    }
                }
                if (hits.size() > 1) {
                    throw std::runtime_error(
                        "E_INVALID_INPUT|EdgeChain: Mehrdeutige Endpunkt-Zuordnung innerhalb tol_mm");
                }
                if (hits.size() == 1) {
                    const size_t ni = hits[0];
                    nodes[ni].incidences.emplace_back(eidx, end_idx);
                    return ni;
                }
                NodeCluster nc;
                nc.rep = p;
                nc.incidences.emplace_back(eidx, end_idx);
                nodes.push_back(std::move(nc));
                return nodes.size() - 1;
            };

            for (size_t i = 0; i < m; ++i) {
                if (edges[i].pts.front().Distance(edges[i].pts.back()) <= tol_mm) {
                    throw std::runtime_error(
                        "E_INVALID_INPUT|EdgeChain: Geschlossene Einzelkante #" +
                        std::to_string(edges[i].id) +
                        " kann nicht eindeutig mit weiteren Kanten verkettet werden");
                }
                const size_t na = assign_node(edges[i].pts.front(), i, 0);
                const size_t nb = assign_node(edges[i].pts.back(), i, 1);
                edge_nodes[i] = {na, nb};
            }

            std::vector<size_t> deg1_nodes;
            for (size_t ni = 0; ni < nodes.size(); ++ni) {
                const size_t deg = nodes[ni].incidences.size();
                if (deg > 2) {
                    throw std::runtime_error(
                        "E_INVALID_INPUT|EdgeChain ist verzweigt/mehrdeutig (Knotengrad " +
                        std::to_string(deg) + " > 2)");
                }
                if (deg == 1) {
                    deg1_nodes.push_back(ni);
                }
            }

            if (deg1_nodes.size() != 0 && deg1_nodes.size() != 2) {
                throw std::runtime_error(
                    "E_INVALID_INPUT|EdgeChain ist nicht zusammenhaengend (" +
                    std::to_string(deg1_nodes.size()) + " offene Enden, Luecke > " +
                    std::to_string(tol_mm) + " mm)");
            }

            const bool is_closed_graph = deg1_nodes.empty();
            if (require_closed && !is_closed_graph) {
                const double open_gap =
                    nodes[deg1_nodes[0]].rep.Distance(nodes[deg1_nodes[1]].rep);
                throw std::runtime_error(
                    "E_INVALID_INPUT|EdgeChain ist offen (Start-Ende-Luecke " +
                    std::to_string(open_gap) + " mm > Toleranz " + std::to_string(tol_mm) + " mm)");
            }

            size_t cur_node = 0;
            size_t cur_edge = 0;
            bool cur_rev = false;
            if (is_closed_graph) {
                cur_edge = 0;
                cur_rev = false;
                cur_node = edge_nodes[0].second;
            } else {
                // Choose deterministic open endpoint closest to edge_ids[0]'s start vertex.
                const gp_Pnt& e0_start = edges[0].pts.front();
                const double d0 = nodes[deg1_nodes[0]].rep.Distance(e0_start);
                const double d1 = nodes[deg1_nodes[1]].rep.Distance(e0_start);
                const size_t start_node = (d0 <= d1) ? deg1_nodes[0] : deg1_nodes[1];
                const auto [eidx, end_idx] = nodes[start_node].incidences[0];
                cur_edge = eidx;
                cur_rev = (end_idx == 1);
                cur_node = cur_rev ? edge_nodes[eidx].first : edge_nodes[eidx].second;
            }

            std::vector<bool> used(m, false);
            size_t visited = 0;
            auto append_edge = [&](size_t eidx, bool rev) {
                const auto& pts = edges[eidx].pts;
                if (!rev) {
                    for (const auto& p : pts) {
                        if (ordered_pts.empty() || ordered_pts.back().Distance(p) > 1e-6) {
                            ordered_pts.push_back(p);
                        }
                    }
                } else {
                    for (size_t k = pts.size(); k > 0; --k) {
                        const auto& p = pts[k - 1];
                        if (ordered_pts.empty() || ordered_pts.back().Distance(p) > 1e-6) {
                            ordered_pts.push_back(p);
                        }
                    }
                }
            };

            used[cur_edge] = true;
            ++visited;
            append_edge(cur_edge, cur_rev);

            while (visited < m) {
                bool found_next = false;
                for (const auto& [cand_e, cand_end] : nodes[cur_node].incidences) {
                    if (!used[cand_e]) {
                        used[cand_e] = true;
                        ++visited;
                        const bool rev = (cand_end == 1);
                        append_edge(cand_e, rev);
                        cur_node = rev ? edge_nodes[cand_e].first : edge_nodes[cand_e].second;
                        found_next = true;
                        break;
                    }
                }
                if (!found_next) {
                    throw std::runtime_error(
                        "E_INVALID_INPUT|EdgeChain ist nicht zusammenhaengend (nur " +
                        std::to_string(visited) + " von " + std::to_string(m) +
                        " Kanten verbunden, Luecke > " + std::to_string(tol_mm) + " mm)");
                }
            }

            if (is_closed_graph) {
                while (ordered_pts.size() > 1 &&
                       ordered_pts.front().Distance(ordered_pts.back()) <= std::max(1e-5, tol_mm)) {
                    ordered_pts.pop_back();
                }
                if (ordered_pts.size() < 3) {
                    throw std::runtime_error(
                        "E_INVALID_INPUT|EdgeChain: Geschlossene Kette ergab < 3 distinkte Punkte");
                }
            } else if (ordered_pts.size() < 2) {
                throw std::runtime_error(
                    "E_INVALID_INPUT|EdgeChain: Offene Kette ergab < 2 distinkte Punkte");
            }
        }

        rust::Vec<double> flat;
        flat.reserve(ordered_pts.size() * 3);
        for (const auto& p : ordered_pts) {
            flat.push_back(p.X());
            flat.push_back(p.Y());
            flat.push_back(p.Z());
        }
        return flat;
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(
            std::string("E_OPERATION_FAILED|OCCT EdgeChain error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in extract_ordered_edge_chain_f64");
    }
}

rust::Vec<CurvatureCombSampleFfi> sample_face_curvature_comb_f64(
    const ShapeHandle& shape,
    uint32_t face_id,
    uint32_t grid_u,
    uint32_t grid_v) {
    OcctScopedLock lock(g_occt_kernel_mutex, "SampleFaceCurvatureCombF64");
    if (shape.shape.IsNull()) {
        throw std::runtime_error("E_NULL_SHAPE|CurvatureComb: Quellgeometrie ist leer");
    }
    try {
        TopTools_IndexedMapOfShape face_map;
        TopExp::MapShapes(shape.shape, TopAbs_FACE, face_map);
        if (face_id < 1 || face_id > static_cast<uint32_t>(face_map.Extent())) {
            throw std::runtime_error("E_INVALID_INPUT|CurvatureComb face_id out of range");
        }
        TopoDS_Face raw_face = TopoDS::Face(face_map.FindKey(static_cast<int>(face_id)));
        TopoDS_Face face = bake_face_location_to_identity(raw_face);
        BRepAdaptor_Surface asurf(face, Standard_True);
        double umin = 0.0, umax = 0.0, vmin = 0.0, vmax = 0.0;
        BRepTools::UVBounds(face, umin, umax, vmin, vmax);
        if (!std::isfinite(umin) || !std::isfinite(umax) ||
            !std::isfinite(vmin) || !std::isfinite(vmax) ||
            (umax - umin) <= 1e-9 || (vmax - vmin) <= 1e-9) {
            throw std::runtime_error("E_OPERATION_FAILED|CurvatureComb: invalid face UV bounds");
        }

        const uint32_t nu = std::clamp(grid_u, 2u, 32u);
        const uint32_t nv = std::clamp(grid_v, 2u, 32u);
        const double face_tol = std::max(BRep_Tool::Tolerance(face), 1e-3);
        const double orient_sign = (face.Orientation() == TopAbs_REVERSED) ? -1.0 : 1.0;

        rust::Vec<CurvatureCombSampleFfi> out;
        out.reserve(static_cast<size_t>(nu) * static_cast<size_t>(nv));
        for (uint32_t iu = 0; iu < nu; ++iu) {
            const double fu = (static_cast<double>(iu) + 0.5) / static_cast<double>(nu);
            const double u = umin + fu * (umax - umin);
            for (uint32_t iv = 0; iv < nv; ++iv) {
                const double fv = (static_cast<double>(iv) + 0.5) / static_cast<double>(nv);
                const double v = vmin + fv * (vmax - vmin);
                gp_Pnt p = asurf.Value(u, v);
                if (!is_valid_coord(p.X()) || !is_valid_coord(p.Y()) || !is_valid_coord(p.Z())) {
                    continue;
                }
                BRepClass_FaceClassifier clf(face, p, face_tol);
                const TopAbs_State st = clf.State();
                if (st != TopAbs_IN && st != TopAbs_ON) {
                    continue;
                }
                BRepLProp_SLProps props(asurf, u, v, 2, 1e-6);
                if (!props.IsNormalDefined() || !props.IsCurvatureDefined()) {
                    continue;
                }
                gp_Dir n = props.Normal();
                if (orient_sign < 0.0) {
                    n.Reverse();
                }
                const double h = orient_sign * props.MeanCurvature();
                const double k = props.GaussianCurvature();
                if (!std::isfinite(h) || !std::isfinite(k)) {
                    continue;
                }
                CurvatureCombSampleFfi s{};
                s.x = p.X();
                s.y = p.Y();
                s.z = p.Z();
                s.nx = n.X();
                s.ny = n.Y();
                s.nz = n.Z();
                s.mean_curvature_inv_mm = h;
                s.gaussian_curvature_inv_mm2 = k;
                out.push_back(s);
            }
        }
        return out;
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(
            std::string("E_OPERATION_FAILED|OCCT CurvatureComb error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in sample_face_curvature_comb_f64");
    }
}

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
    SurfaceSeamContinuityFfiResult& report) {
    OcctScopedLock lock(g_occt_kernel_mutex, "BoundaryPatchSupportedVerified");
    report = SurfaceSeamContinuityFfiResult{};
    report.requested_level = requested_level;
    report.achieved_level = 0;
    report.qualified_seam_count = 0;
    report.total_boundary_edge_count = 0;
    const uint32_t n_samples = std::clamp(samples_per_edge, 17u, 41u);
    report.sample_count_per_seam = n_samples;
    report.pos_tol_mm = pos_tol_mm;
    report.angle_tol_deg = angle_tol_deg;
    report.curvature_tol_inv_mm = curvature_tol_inv_mm;
    report.max_position_gap_mm = 0.0;
    report.has_normal_angle = false;
    report.max_normal_angle_deg = 0.0;
    report.has_curvature_diff = false;
    report.max_curvature_diff_inv_mm = 0.0;
    report.meets_requested = false;

    if (shape.shape.IsNull()) {
        throw std::runtime_error("E_NULL_SHAPE|BoundaryPatch: Quellgeometrie ist leer");
    }
    if (boundary_xyz.size() < 9 || (boundary_xyz.size() % 3) != 0) {
        throw std::runtime_error(
            "E_INVALID_INPUT|BoundaryPatch requires at least 3 3D boundary points");
    }
    if ((guide_xyz.size() % 3) != 0 || !std::isfinite(thickness_mm) ||
        thickness_mm < 0.05 || thickness_mm > 500.0) {
        throw std::runtime_error("E_INVALID_INPUT|BoundaryPatch invalid thickness or guides");
    }
    if (requested_level < 2 || requested_level > 3) {
        throw std::runtime_error(
            "E_INVALID_INPUT|Supported boundary patch requires G1 (2) or G2 (3) requested continuity");
    }
    if (!std::isfinite(pos_tol_mm) || pos_tol_mm <= 0.0 ||
        !std::isfinite(angle_tol_deg) || angle_tol_deg <= 0.0 ||
        !std::isfinite(curvature_tol_inv_mm) || curvature_tol_inv_mm <= 0.0) {
        throw std::runtime_error("E_INVALID_INPUT|BoundaryPatch tolerances must be finite and > 0");
    }

    try {
        TopTools_IndexedMapOfShape face_map;
        TopExp::MapShapes(shape.shape, TopAbs_FACE, face_map);
        if (support_face_id < 1 || support_face_id > static_cast<uint32_t>(face_map.Extent())) {
            throw std::runtime_error(
                "E_INVALID_INPUT|BoundaryPatch support_face_id out of range (" +
                std::to_string(support_face_id) + " / " + std::to_string(face_map.Extent()) + ")");
        }
        TopoDS_Face raw_support = TopoDS::Face(face_map.FindKey(static_cast<int>(support_face_id)));
        TopoDS_Face support_face_clean = bake_face_location_to_identity(raw_support);
        TopLoc_Location surf_loc;
        Handle(Geom_Surface) surf = BRep_Tool::Surface(support_face_clean, surf_loc);
        if (!surf.IsNull() && !surf_loc.IsIdentity()) {
            Handle(Geom_Surface) xf_surf =
                Handle(Geom_Surface)::DownCast(surf->Transformed(surf_loc.Transformation()));
            if (!xf_surf.IsNull()) {
                surf = xf_surf;
            }
        }
        if (surf.IsNull()) {
            throw std::runtime_error("E_OPERATION_FAILED|BoundaryPatch support face has null surface");
        }
        BRepAdaptor_Surface supp_adapt(support_face_clean, Standard_True);
        const bool supp_is_planar = (supp_adapt.GetType() == GeomAbs_Plane);
        const double supp_orient_sign =
            (support_face_clean.Orientation() == TopAbs_REVERSED) ? -1.0 : 1.0;
        const double face_class_tol = std::max(BRep_Tool::Tolerance(support_face_clean), 1e-3);
        const double vert_qual_tol = std::max(0.05, std::min(0.25, pos_tol_mm * 2.5));

        struct BoundVertex {
            gp_Pnt raw_p3d;
            gp_Pnt proj_p3d;
            gp_Pnt2d uv;
            double dist_to_surf = 0.0;
            bool within_3d_tol = false;
            bool in_trimmed_face = false;
        };

        ShapeAnalysis_Surface sas(surf);
        std::vector<BoundVertex> pts;
        const size_t n_b = boundary_xyz.size() / 3;
        pts.reserve(n_b);
        for (size_t i = 0; i < n_b; ++i) {
            gp_Pnt raw(boundary_xyz[3 * i], boundary_xyz[3 * i + 1], boundary_xyz[3 * i + 2]);
            if (!is_valid_coord(raw.X()) || !is_valid_coord(raw.Y()) || !is_valid_coord(raw.Z())) {
                throw std::runtime_error("E_INVALID_INPUT|BoundaryPatch non-finite coordinates");
            }
            if (!pts.empty() && pts.back().raw_p3d.Distance(raw) <= 1e-5) {
                continue;
            }
            gp_Pnt2d uv = sas.ValueOfUV(raw, 1e-6);
            gp_Pnt proj = surf->Value(uv.X(), uv.Y());
            double dist = raw.Distance(proj);
            if (!std::isfinite(dist) || dist > 1e-4) {
                GeomAPI_ProjectPointOnSurf proj_api(raw, surf);
                if (proj_api.NbPoints() > 0) {
                    const double d2 = proj_api.LowerDistance();
                    if (std::isfinite(d2) && (!std::isfinite(dist) || d2 < dist)) {
                        Standard_Real pu = 0.0, pv = 0.0;
                        proj_api.LowerDistanceParameters(pu, pv);
                        uv = gp_Pnt2d(pu, pv);
                        proj = proj_api.NearestPoint();
                        dist = d2;
                    }
                }
            }
            BoundVertex bv;
            bv.raw_p3d = raw;
            bv.proj_p3d = proj;
            bv.uv = uv;
            bv.dist_to_surf = std::isfinite(dist) ? dist : 1e9;
            bv.within_3d_tol = (bv.dist_to_surf <= vert_qual_tol);
            if (bv.within_3d_tol) {
                BRepClass_FaceClassifier clf(support_face_clean, proj, face_class_tol);
                const TopAbs_State st = clf.State();
                bv.in_trimmed_face = (st == TopAbs_IN || st == TopAbs_ON);
            }
            pts.push_back(bv);
        }
        while (pts.size() > 1 && pts.front().raw_p3d.Distance(pts.back().raw_p3d) <= 1e-5) {
            pts.pop_back();
        }
        if (pts.size() < 3) {
            throw std::runtime_error("E_INVALID_INPUT|BoundaryPatch needs >= 3 distinct points");
        }

        const size_t m_edges = pts.size();
        report.total_boundary_edge_count = static_cast<uint32_t>(m_edges);

        std::vector<bool> is_qualified_edge(m_edges, false);
        std::vector<std::string> edge_disqual_reason(m_edges);
        std::vector<gp_Pnt2d> edge_uv_a(m_edges);
        std::vector<gp_Pnt2d> edge_uv_b(m_edges);
        std::vector<TopoDS_Edge> built_edges(m_edges);
        std::vector<gp_Pnt> vertex_p3d(m_edges);
        for (size_t i = 0; i < m_edges; ++i) {
            vertex_p3d[i] = pts[i].raw_p3d;
        }

        size_t qualified_count = 0;
        std::vector<gp_Pnt2d> qualified_uv_mids;

        static constexpr double kQualFracs[7] = {0.0, 0.2, 0.4, 0.5, 0.6, 0.8, 1.0};
        for (size_t i = 0; i < m_edges; ++i) {
            const size_t next = (i + 1) % m_edges;
            if (!pts[i].within_3d_tol || !pts[next].within_3d_tol) {
                std::ostringstream oss;
                oss << std::fixed << std::setprecision(3)
                    << "Endpunkt-Abstand zur Stuetzflaeche ("
                    << std::max(pts[i].dist_to_surf, pts[next].dist_to_surf)
                    << " mm) > Toleranz (" << vert_qual_tol << " mm)";
                edge_disqual_reason[i] = oss.str();
                continue;
            }
            if (!pts[i].in_trimmed_face || !pts[next].in_trimmed_face) {
                edge_disqual_reason[i] =
                    "Endpunkt liegt ausserhalb der getrimmten Stuetzflaeche (TopAbs_OUT)";
                continue;
            }

            gp_Pnt2d uv_a = pts[i].uv;
            gp_Pnt2d uv_b = pts[next].uv;
            if (surf->IsUPeriodic()) {
                const double per = surf->UPeriod();
                if (std::isfinite(per) && per > 1e-12 &&
                    std::isfinite(uv_a.X()) && std::isfinite(uv_b.X())) {
                    const double delta = std::remainder(uv_b.X() - uv_a.X(), per);
                    if (std::isfinite(delta)) {
                        uv_b.SetX(uv_a.X() + delta);
                    }
                }
            }
            if (surf->IsVPeriodic()) {
                const double per = surf->VPeriod();
                if (std::isfinite(per) && per > 1e-12 &&
                    std::isfinite(uv_a.Y()) && std::isfinite(uv_b.Y())) {
                    const double delta = std::remainder(uv_b.Y() - uv_a.Y(), per);
                    if (std::isfinite(delta)) {
                        uv_b.SetY(uv_a.Y() + delta);
                    }
                }
            }
            if (uv_a.Distance(uv_b) <= 1e-9) {
                edge_disqual_reason[i] = "Degeneriertes UV-Segment auf Stuetzflaeche";
                continue;
            }

            const gp_Pnt& a3 = pts[i].raw_p3d;
            const gp_Pnt& b3 = pts[next].raw_p3d;
            const double chord_len = a3.Distance(b3);
            if (!std::isfinite(chord_len) || chord_len <= 1e-6) {
                edge_disqual_reason[i] = "Degenerierte Null-Laengen-Randkante";
                continue;
            }

            bool seg_ok = true;
            std::string seg_reason;
            for (double t : kQualFracs) {
                gp_Pnt2d uv_t(
                    uv_a.X() + t * (uv_b.X() - uv_a.X()),
                    uv_a.Y() + t * (uv_b.Y() - uv_a.Y()));
                gp_Pnt p_surf = surf->Value(uv_t.X(), uv_t.Y());
                if (!is_valid_coord(p_surf.X()) || !is_valid_coord(p_surf.Y()) ||
                    !is_valid_coord(p_surf.Z())) {
                    seg_ok = false;
                    seg_reason = "Ungueltiger Stuetzflaechenpunkt entlang der Kante";
                    break;
                }
                BRepClass_FaceClassifier clf(support_face_clean, p_surf, face_class_tol);
                const TopAbs_State st = clf.State();
                if (st != TopAbs_IN && st != TopAbs_ON) {
                    std::ostringstream oss;
                    oss << std::fixed << std::setprecision(2)
                        << "Kantenpunkt bei t=" << t
                        << " liegt ausserhalb der getrimmten Stuetzflaeche (TopAbs_OUT)";
                    seg_ok = false;
                    seg_reason = oss.str();
                    break;
                }

                // Interior chord vs surface check: prevents oblique chords cutting across empty space
                // or deviating sideways off curved/trimmed support faces.
                if (t > 0.0 && t < 1.0) {
                    gp_Pnt p_chord(
                        a3.X() + t * (b3.X() - a3.X()),
                        a3.Y() + t * (b3.Y() - a3.Y()),
                        a3.Z() + t * (b3.Z() - a3.Z()));
                    const double chord_gap = p_chord.Distance(p_surf);
                    if (supp_is_planar) {
                        if (!std::isfinite(chord_gap) || chord_gap > vert_qual_tol) {
                            std::ostringstream oss;
                            oss << std::fixed << std::setprecision(3)
                                << "Sehnenabweichung " << chord_gap
                                << " mm > planare Toleranz " << vert_qual_tol << " mm";
                            seg_ok = false;
                            seg_reason = oss.str();
                            break;
                        }
                    } else {
                        // Curved support face: bound allowed sagitta by local principal curvature
                        // and require chord-to-surface offset to be predominantly normal to the face.
                        double max_k = 0.0;
                        gp_Vec surf_n_unit(0.0, 0.0, 0.0);
                        bool has_normal = false;
                        BRepLProp_SLProps loc_props(supp_adapt, uv_t.X(), uv_t.Y(), 2, 1e-6);
                        if (loc_props.IsNormalDefined()) {
                            gp_Dir nd = loc_props.Normal();
                            surf_n_unit = gp_Vec(nd.X(), nd.Y(), nd.Z());
                            has_normal = true;
                        }
                        if (loc_props.IsCurvatureDefined()) {
                            const double k1 = std::abs(loc_props.MinCurvature());
                            const double k2 = std::abs(loc_props.MaxCurvature());
                            if (std::isfinite(k1)) max_k = std::max(max_k, k1);
                            if (std::isfinite(k2)) max_k = std::max(max_k, k2);
                        }
                        // Exact parabolic sagitta factor 4*t*(1-t) * (k * L^2 / 8) with 1.6x circular margin,
                        // strictly capped at 0.15 * chord_len to reject wide chords cutting through solids.
                        const double sagitta_bound = std::min(
                            0.15 * chord_len,
                            vert_qual_tol + 1.6 * (0.5 * t * (1.0 - t) * max_k * chord_len * chord_len));
                        if (!std::isfinite(chord_gap) || chord_gap > sagitta_bound) {
                            std::ostringstream oss;
                            oss << std::fixed << std::setprecision(3)
                                << "Sehnenabweichung " << chord_gap
                                << " mm > Kruemmungsgrenze " << sagitta_bound
                                << " mm bei t=" << t;
                            seg_ok = false;
                            seg_reason = oss.str();
                            break;
                        }
                        if (has_normal && chord_gap > vert_qual_tol) {
                            gp_Vec off_vec(p_chord, p_surf);
                            const double off_mag = off_vec.Magnitude();
                            const double normal_comp = std::abs(off_vec.Dot(surf_n_unit));
                            const double lateral_comp =
                                std::sqrt(std::max(0.0, off_mag * off_mag - normal_comp * normal_comp));
                            if (lateral_comp > std::max(vert_qual_tol, 0.25 * off_mag)) {
                                std::ostringstream oss;
                                oss << std::fixed << std::setprecision(3)
                                    << "Laterale Sehnenabweichung " << lateral_comp
                                    << " mm (schraege Kante ausserhalb der Geodaete)";
                                seg_ok = false;
                                seg_reason = oss.str();
                                break;
                            }
                        }
                    }
                }
            }
            if (!seg_ok) {
                edge_disqual_reason[i] = seg_reason;
                continue;
            }

            GCE2d_MakeSegment seg2d(uv_a, uv_b);
            if (!seg2d.IsDone()) {
                edge_disqual_reason[i] = "2D-PCurve-Segment auf Stuetzflaeche fehlgeschlagen";
                continue;
            }
            Handle(Geom2d_TrimmedCurve) c2d = seg2d.Value();
            BRepBuilderAPI_MakeEdge mk_on_surf(
                c2d, surf, c2d->FirstParameter(), c2d->LastParameter());
            if (!mk_on_surf.IsDone() || mk_on_surf.Edge().IsNull()) {
                throw std::runtime_error(
                    "E_OPERATION_FAILED|BoundaryPatch 2D PCurve edge construction on support face failed");
            }
            TopoDS_Edge e = mk_on_surf.Edge();
            if (!BRepLib::BuildCurve3d(e, 1e-4)) {
                throw std::runtime_error(
                    "E_OPERATION_FAILED|BoundaryPatch BuildCurve3d on support surface edge failed");
            }
            ShapeFix_Edge sfe;
            sfe.FixAddPCurve(e, support_face_clean, Standard_False, 1e-4);
            sfe.FixSameParameter(e, 1e-4);

            TopoDS_Vertex vf = TopExp::FirstVertex(e, Standard_True);
            TopoDS_Vertex vl = TopExp::LastVertex(e, Standard_True);
            if (!vf.IsNull()) {
                vertex_p3d[i] = BRep_Tool::Pnt(vf);
            }
            if (!vl.IsNull()) {
                vertex_p3d[next] = BRep_Tool::Pnt(vl);
            }
            built_edges[i] = e;
            edge_uv_a[i] = uv_a;
            edge_uv_b[i] = uv_b;
            is_qualified_edge[i] = true;
            qualified_uv_mids.emplace_back(
                0.5 * (uv_a.X() + uv_b.X()),
                0.5 * (uv_a.Y() + uv_b.Y()));
            ++qualified_count;
        }

        report.qualified_seam_count = static_cast<uint32_t>(qualified_count);

        // STRICT FAIL-CLOSED: NEVER fall back to unconstrained C0/G2 free fill when 0 edges qualify!
        if (qualified_count == 0) {
            std::ostringstream diag;
            diag << "Keine der " << m_edges
                 << " Randkanten qualifiziert an der getrimmten Stuetzflaeche F"
                 << support_face_id << " (kein stiller Free-Fill-Fallback): ";
            for (size_t i = 0; i < m_edges; ++i) {
                SeamEdgeContinuityFfi se{};
                se.boundary_edge_index = static_cast<uint32_t>(i);
                se.qualified_on_support = false;
                se.sample_count = 0;
                se.valid_normal_samples = 0;
                se.valid_curvature_samples = 0;
                se.max_position_gap_mm =
                    std::max(pts[i].dist_to_surf, pts[(i + 1) % m_edges].dist_to_surf);
                se.max_normal_angle_deg = 0.0;
                se.has_curvature_diff = false;
                se.max_curvature_diff_inv_mm = 0.0;
                se.curvature_unverified = false;
                se.achieved_level = 0;
                se.diagnostic = rust::String(edge_disqual_reason[i]);
                report.seam_edges.push_back(std::move(se));
                if (i < 3) {
                    if (i > 0) diag << "; ";
                    diag << "Kante " << i << ": " << edge_disqual_reason[i];
                }
            }
            if (m_edges > 3) {
                diag << "; ...";
            }
            report.achieved_level = 0;
            report.meets_requested = false;
            report.diagnostic = rust::String(diag.str());
            return nullptr;
        }

        for (size_t i = 0; i < m_edges; ++i) {
            if (is_qualified_edge[i]) {
                continue;
            }
            const size_t next = (i + 1) % m_edges;
            if (vertex_p3d[i].Distance(vertex_p3d[next]) <= 1e-6) {
                throw std::runtime_error(
                    "E_INVALID_INPUT|BoundaryPatch degenerate zero-length free boundary edge");
            }
            BRepBuilderAPI_MakeEdge mk_free(vertex_p3d[i], vertex_p3d[next]);
            if (!mk_free.IsDone() || mk_free.Edge().IsNull()) {
                throw std::runtime_error(
                    "E_OPERATION_FAILED|BoundaryPatch free C0 boundary MakeEdge failed");
            }
            built_edges[i] = mk_free.Edge();
        }

        const size_t n_g = guide_xyz.size() / 3;
        std::vector<gp_Pnt> guide_pts;
        guide_pts.reserve(n_g);
        for (size_t i = 0; i < n_g; ++i) {
            gp_Pnt g(guide_xyz[3 * i], guide_xyz[3 * i + 1], guide_xyz[3 * i + 2]);
            if (!is_valid_coord(g.X()) || !is_valid_coord(g.Y()) || !is_valid_coord(g.Z())) {
                throw std::runtime_error(
                    "E_INVALID_INPUT|BoundaryPatch non-finite interior guide point");
            }
            guide_pts.push_back(g);
        }

        constexpr double RAD_TO_DEG = 180.0 / 3.14159265358979323846;
        constexpr double DEG_TO_RAD = 3.14159265358979323846 / 180.0;
        const GeomAbs_Shape fill_order = (requested_level == 3) ? GeomAbs_G2 : GeomAbs_G1;
        const bool all_edges_on_support = (qualified_count == m_edges);

        // Independent real B-Rep seam measurement on a candidate filled TopoDS_Face.
        auto evaluate_patch_seams = [&](const TopoDS_Face& cand_raw,
                                        SurfaceSeamContinuityFfiResult& eval_out) -> TopoDS_Face {
            TopoDS_Face patch_clean = bake_face_location_to_identity(cand_raw);
            TopLoc_Location p_loc;
            Handle(Geom_Surface) patch_surf = BRep_Tool::Surface(patch_clean, p_loc);
            if (!patch_surf.IsNull() && !p_loc.IsIdentity()) {
                Handle(Geom_Surface) xf_p = Handle(Geom_Surface)::DownCast(
                    patch_surf->Transformed(p_loc.Transformation()));
                if (!xf_p.IsNull()) {
                    patch_surf = xf_p;
                }
            }
            if (patch_surf.IsNull()) {
                eval_out.achieved_level = 0;
                eval_out.meets_requested = false;
                eval_out.diagnostic = rust::String("Gefuellte Patch-Flaeche besitzt keine Geometrie");
                return TopoDS_Face();
            }

            BRepAdaptor_Surface patch_adapt(patch_clean, Standard_True);
            ShapeAnalysis_Surface patch_sas(patch_surf);
            const double patch_orient_base =
                (patch_clean.Orientation() == TopAbs_REVERSED) ? -1.0 : 1.0;

            // Determine one consistent global normal sign alignment for the whole patch face
            // relative to support_face_clean (so mid-seam flips are NEVER hidden by abs(dot)).
            double dot_accum = 0.0;
            for (size_t i = 0; i < m_edges; ++i) {
                if (!is_qualified_edge[i]) continue;
                const gp_Pnt2d uv_m(
                    0.5 * (edge_uv_a[i].X() + edge_uv_b[i].X()),
                    0.5 * (edge_uv_a[i].Y() + edge_uv_b[i].Y()));
                const gp_Pnt ps = surf->Value(uv_m.X(), uv_m.Y());
                const gp_Pnt2d uvp = patch_sas.ValueOfUV(ps, 1e-6);
                BRepLProp_SLProps s_prop(supp_adapt, uv_m.X(), uv_m.Y(), 1, 1e-6);
                BRepLProp_SLProps p_prop(patch_adapt, uvp.X(), uvp.Y(), 1, 1e-6);
                if (s_prop.IsNormalDefined() && p_prop.IsNormalDefined()) {
                    gp_Vec ns(s_prop.Normal().X(), s_prop.Normal().Y(), s_prop.Normal().Z());
                    gp_Vec np(p_prop.Normal().X(), p_prop.Normal().Y(), p_prop.Normal().Z());
                    ns *= supp_orient_sign;
                    np *= patch_orient_base;
                    dot_accum += ns.Dot(np);
                }
            }
            const double global_patch_sign = (dot_accum < 0.0) ? -1.0 : 1.0;
            const double patch_eff_sign = patch_orient_base * global_patch_sign;

            eval_out.seam_edges.clear();
            eval_out.max_position_gap_mm = 0.0;
            eval_out.has_normal_angle = true;
            eval_out.max_normal_angle_deg = 0.0;
            eval_out.has_curvature_diff = (requested_level == 3);
            eval_out.max_curvature_diff_inv_mm = 0.0;
            bool any_curv_unverified = false;
            uint8_t min_achieved = 3;
            std::vector<std::string> failure_notes;

            const int deriv_order = (requested_level == 3) ? 2 : 1;
            for (size_t i = 0; i < m_edges; ++i) {
                SeamEdgeContinuityFfi se{};
                se.boundary_edge_index = static_cast<uint32_t>(i);
                se.qualified_on_support = is_qualified_edge[i];
                if (!is_qualified_edge[i]) {
                    se.sample_count = 0;
                    se.valid_normal_samples = 0;
                    se.valid_curvature_samples = 0;
                    se.max_position_gap_mm =
                        std::max(pts[i].dist_to_surf, pts[(i + 1) % m_edges].dist_to_surf);
                    se.max_normal_angle_deg = 0.0;
                    se.has_curvature_diff = false;
                    se.max_curvature_diff_inv_mm = 0.0;
                    se.curvature_unverified = false;
                    se.achieved_level = 0;
                    se.diagnostic = rust::String(edge_disqual_reason[i]);
                    eval_out.seam_edges.push_back(std::move(se));
                    continue;
                }

                se.sample_count = n_samples;
                double edge_max_gap = 0.0;
                double edge_max_ang = 0.0;
                double edge_max_curv = 0.0;
                uint32_t valid_norm = 0;
                uint32_t valid_curv = 0;
                bool edge_curv_failed = false;

                for (uint32_t k = 0; k < n_samples; ++k) {
                    const double frac =
                        static_cast<double>(k) / static_cast<double>(n_samples - 1);
                    const gp_Pnt2d uv_s(
                        edge_uv_a[i].X() + frac * (edge_uv_b[i].X() - edge_uv_a[i].X()),
                        edge_uv_a[i].Y() + frac * (edge_uv_b[i].Y() - edge_uv_a[i].Y()));
                    const gp_Pnt p_s = surf->Value(uv_s.X(), uv_s.Y());

                    gp_Pnt2d uv_p = patch_sas.ValueOfUV(p_s, 1e-6);
                    gp_Pnt p_p = patch_surf->Value(uv_p.X(), uv_p.Y());
                    double gap = p_s.Distance(p_p);
                    if (!std::isfinite(gap) || gap > 1e-3) {
                        GeomAPI_ProjectPointOnSurf proj_p(p_s, patch_surf);
                        if (proj_p.NbPoints() > 0) {
                            const double d2 = proj_p.LowerDistance();
                            if (std::isfinite(d2) && (!std::isfinite(gap) || d2 < gap)) {
                                Standard_Real pu = 0.0, pv = 0.0;
                                proj_p.LowerDistanceParameters(pu, pv);
                                uv_p = gp_Pnt2d(pu, pv);
                                p_p = proj_p.NearestPoint();
                                gap = d2;
                            }
                        }
                    }
                    if (!std::isfinite(gap)) {
                        gap = 1e9;
                    }
                    edge_max_gap = std::max(edge_max_gap, gap);

                    BRepLProp_SLProps s_prop(supp_adapt, uv_s.X(), uv_s.Y(), deriv_order, 1e-6);
                    BRepLProp_SLProps p_prop(patch_adapt, uv_p.X(), uv_p.Y(), deriv_order, 1e-6);
                    if (s_prop.IsNormalDefined() && p_prop.IsNormalDefined()) {
                        gp_Vec ns(s_prop.Normal().X(), s_prop.Normal().Y(), s_prop.Normal().Z());
                        gp_Vec np(p_prop.Normal().X(), p_prop.Normal().Y(), p_prop.Normal().Z());
                        ns *= supp_orient_sign;
                        np *= patch_eff_sign;
                        const double cos_a = std::clamp(ns.Dot(np), -1.0, 1.0);
                        const double ang_deg = std::acos(cos_a) * RAD_TO_DEG;
                        if (std::isfinite(ang_deg)) {
                            ++valid_norm;
                            edge_max_ang = std::max(edge_max_ang, ang_deg);
                        }
                    }

                    if (requested_level == 3) {
                        if (s_prop.IsCurvatureDefined() && p_prop.IsCurvatureDefined()) {
                            const double hs = supp_orient_sign * s_prop.MeanCurvature();
                            const double hp = patch_eff_sign * p_prop.MeanCurvature();
                            const double s_k1 = supp_orient_sign * s_prop.MinCurvature();
                            const double s_k2 = supp_orient_sign * s_prop.MaxCurvature();
                            const double p_k1 = patch_eff_sign * p_prop.MinCurvature();
                            const double p_k2 = patch_eff_sign * p_prop.MaxCurvature();
                            if (std::isfinite(hs) && std::isfinite(hp) &&
                                std::isfinite(s_k1) && std::isfinite(s_k2) &&
                                std::isfinite(p_k1) && std::isfinite(p_k2)) {
                                const double s_lo = std::min(s_k1, s_k2);
                                const double s_hi = std::max(s_k1, s_k2);
                                const double p_lo = std::min(p_k1, p_k2);
                                const double p_hi = std::max(p_k1, p_k2);
                                const double cdiff = std::max({
                                    std::abs(hp - hs),
                                    std::abs(p_lo - s_lo),
                                    std::abs(p_hi - s_hi)
                                });
                                if (std::isfinite(cdiff)) {
                                    ++valid_curv;
                                    edge_max_curv = std::max(edge_max_curv, cdiff);
                                } else {
                                    edge_curv_failed = true;
                                }
                            } else {
                                edge_curv_failed = true;
                            }
                        } else {
                            edge_curv_failed = true;
                        }
                    }
                }

                se.valid_normal_samples = valid_norm;
                se.valid_curvature_samples = valid_curv;
                se.max_position_gap_mm = edge_max_gap;
                se.max_normal_angle_deg = edge_max_ang;
                if (requested_level == 3) {
                    se.curvature_unverified = edge_curv_failed || (valid_curv < n_samples);
                    se.has_curvature_diff = !se.curvature_unverified;
                    se.max_curvature_diff_inv_mm = se.has_curvature_diff ? edge_max_curv : 0.0;
                    if (se.curvature_unverified) {
                        any_curv_unverified = true;
                    } else {
                        eval_out.max_curvature_diff_inv_mm =
                            std::max(eval_out.max_curvature_diff_inv_mm, edge_max_curv);
                    }
                } else {
                    se.curvature_unverified = false;
                    se.has_curvature_diff = false;
                    se.max_curvature_diff_inv_mm = 0.0;
                }

                eval_out.max_position_gap_mm =
                    std::max(eval_out.max_position_gap_mm, edge_max_gap);
                eval_out.max_normal_angle_deg =
                    std::max(eval_out.max_normal_angle_deg, edge_max_ang);

                uint8_t edge_level = 0;
                std::ostringstream e_diag;
                if (edge_max_gap > pos_tol_mm || !std::isfinite(edge_max_gap)) {
                    edge_level = 0;
                    e_diag << std::fixed << std::setprecision(4)
                           << "G0-Positionsluecke " << edge_max_gap << " mm > Toleranz "
                           << pos_tol_mm << " mm";
                } else if (valid_norm < n_samples) {
                    edge_level = 1;
                    e_diag << "Flaechennormale an " << (n_samples - valid_norm)
                           << "/" << n_samples << " Stationen undefiniert (G1 unverifiziert)";
                } else if (edge_max_ang > angle_tol_deg || !std::isfinite(edge_max_ang)) {
                    edge_level = 1;
                    e_diag << std::fixed << std::setprecision(3)
                           << "G1-Normalenwinkel " << edge_max_ang << " deg > Toleranz "
                           << angle_tol_deg << " deg";
                } else if (requested_level == 2) {
                    edge_level = 2;
                } else {
                    if (se.curvature_unverified) {
                        edge_level = 2;
                        e_diag << "G2-Kruemmungsableitung an " << (n_samples - valid_curv)
                               << "/" << n_samples
                               << " Stationen fehlgeschlagen (G2 unverifiziert, nicht 0.0)";
                    } else if (edge_max_curv > curvature_tol_inv_mm) {
                        edge_level = 2;
                        e_diag << std::fixed << std::setprecision(4)
                               << "G2-Kruemmungssprung " << edge_max_curv << " 1/mm > Toleranz "
                               << curvature_tol_inv_mm << " 1/mm";
                    } else {
                        edge_level = 3;
                    }
                }
                se.achieved_level = edge_level;
                const std::string e_diag_str = e_diag.str();
                if (!e_diag_str.empty()) {
                    se.diagnostic = rust::String(e_diag_str);
                    failure_notes.push_back("Kante " + std::to_string(i) + ": " + e_diag_str);
                }
                min_achieved = std::min(min_achieved, edge_level);
                eval_out.seam_edges.push_back(std::move(se));
            }

            if (requested_level == 3 && any_curv_unverified) {
                eval_out.has_curvature_diff = false;
                eval_out.max_curvature_diff_inv_mm = 0.0;
            }
            eval_out.achieved_level = min_achieved;
            eval_out.meets_requested = (min_achieved >= requested_level);
            if (!eval_out.meets_requested) {
                std::ostringstream msg;
                msg << "Angeforderte Kontinuitaet G" << static_cast<int>(requested_level - 1)
                    << " an Stuetzflaeche F" << support_face_id << " nicht erreicht (erreicht: ";
                if (min_achieved == 0) {
                    msg << "Keine";
                } else {
                    msg << "G" << static_cast<int>(min_achieved - 1);
                }
                msg << ")";
                if (!failure_notes.empty()) {
                    msg << " — " << failure_notes[0];
                }
                eval_out.diagnostic = rust::String(msg.str());
            } else {
                eval_out.diagnostic = rust::String("");
            }
            return patch_clean;
        };

        struct AttemptCfg {
            int deg;
            int nb_pts;
            int nb_iter;
            double tol2d;
            double tol3d;
            double tolang;
            double tolcurv;
            int max_deg;
            int max_seg;
            GeomAbs_Shape order;
            bool load_init_surface;
        };
        const double ang_rad = angle_tol_deg * DEG_TO_RAD;
        std::vector<AttemptCfg> attempts;
        if (requested_level == 3) {
            // OCCT GeomPlate_BuildPlateSurface supports Degree up to 4 (i+2 for G2);
            // higher Degree values throw Standard_ConstructionError in Plate_Plate::SolveTI.
            attempts.push_back(AttemptCfg{
                4, 15, 2, 1e-4,
                std::min(1e-3, pos_tol_mm * 0.5),
                std::min(0.01, ang_rad * 0.75),
                std::min(0.05, std::max(0.01, curvature_tol_inv_mm)),
                8, 9, GeomAbs_G2, false
            });
            if (all_edges_on_support) {
                attempts.push_back(AttemptCfg{
                    4, 15, 2, 1e-4,
                    std::min(1e-3, pos_tol_mm * 0.5),
                    std::min(0.01, ang_rad * 0.75),
                    std::min(0.05, std::max(0.01, curvature_tol_inv_mm)),
                    8, 9, GeomAbs_G2, true
                });
            }
            attempts.push_back(AttemptCfg{
                4, 20, 3, 5e-4,
                std::min(2e-3, pos_tol_mm),
                std::min(0.02, ang_rad),
                0.1,
                9, 12, GeomAbs_G2, false
            });
            // Diagnostic fallback: if OCCT's G2 plate solver throws, evaluate a G1 candidate
            // against the STRICT independent G2 curvature verifier (fails closed unless real
            // BRepLProp_SLProps curvature diff <= curvature_tol_inv_mm!).
            attempts.push_back(AttemptCfg{
                4, 18, 3, 1e-4,
                std::min(1e-3, pos_tol_mm * 0.5),
                std::min(0.01, ang_rad * 0.5),
                0.1,
                8, 12, GeomAbs_G1, false
            });
        } else {
            attempts.push_back(AttemptCfg{
                3, 15, 2, 1e-4,
                std::min(1e-3, pos_tol_mm * 0.25),
                std::min(0.015, ang_rad * 0.8),
                0.15, 8, 9, fill_order, false
            });
            attempts.push_back(AttemptCfg{
                4, 21, 3, 2e-4,
                std::min(2e-3, pos_tol_mm * 0.5),
                std::min(0.02, ang_rad),
                0.15, 8, 12, fill_order, all_edges_on_support
            });
        }

        TopoDS_Face best_patch_face;
        SurfaceSeamContinuityFfiResult best_report = report;
        bool have_candidate = false;
        std::string last_occt_error;

        // When all boundary edges lie on `support_face_clean` and no interior guide deformation
        // is requested, try constructing the exact trimmed patch face directly on `surf` first
        // and verify it through the exact same independent `evaluate_patch_seams` pipeline.
        if (all_edges_on_support && guide_pts.empty()) {
            try {
                BRepBuilderAPI_MakeWire mw;
                for (size_t i = 0; i < m_edges; ++i) {
                    mw.Add(built_edges[i]);
                }
                if (mw.IsDone() && !mw.Wire().IsNull()) {
                    BRepBuilderAPI_MakeFace mf(surf, mw.Wire(), Standard_True);
                    if (mf.IsDone() && !mf.Face().IsNull()) {
                        TopoDS_Face direct_face = mf.Face();
                        ShapeFix_Face sff(direct_face);
                        sff.Perform();
                        if (!sff.Face().IsNull()) {
                            direct_face = sff.Face();
                        }
                        SurfaceSeamContinuityFfiResult cand_rep = report;
                        TopoDS_Face cleaned = evaluate_patch_seams(direct_face, cand_rep);
                        if (!cleaned.IsNull() && cand_rep.meets_requested) {
                            best_patch_face = cleaned;
                            best_report = std::move(cand_rep);
                            have_candidate = true;
                        }
                    }
                }
            } catch (const Standard_Failure& ex) {
                last_occt_error = occt_err_msg(ex);
            }
        }

        for (const auto& cfg : attempts) {
            if (have_candidate && best_report.meets_requested) {
                break;
            }
            TopoDS_Face cand_face;
            try {
                BRepOffsetAPI_MakeFilling filler(
                    cfg.deg, cfg.nb_pts, cfg.nb_iter, Standard_False,
                    cfg.tol2d, cfg.tol3d, cfg.tolang, cfg.tolcurv,
                    cfg.max_deg, cfg.max_seg);
                if (cfg.load_init_surface) {
                    filler.LoadInitSurface(support_face_clean);
                }
                for (size_t i = 0; i < m_edges; ++i) {
                    if (is_qualified_edge[i]) {
                        filler.Add(built_edges[i], support_face_clean, cfg.order, Standard_True);
                    } else {
                        filler.Add(built_edges[i], GeomAbs_C0, Standard_True);
                    }
                }
                for (const auto& g : guide_pts) {
                    filler.Add(g);
                }
                filler.Build();
                if (filler.IsDone() && !filler.Shape().IsNull()) {
                    const TopoDS_Shape& fs = filler.Shape();
                    if (fs.ShapeType() == TopAbs_FACE) {
                        cand_face = TopoDS::Face(fs);
                    } else {
                        TopExp_Explorer fexp(fs, TopAbs_FACE);
                        if (fexp.More()) {
                            cand_face = TopoDS::Face(fexp.Current());
                        }
                    }
                }
            } catch (const Standard_Failure& ex) {
                last_occt_error = occt_err_msg(ex);
                cand_face.Nullify();
            }
            if (cand_face.IsNull()) {
                continue;
            }

            SurfaceSeamContinuityFfiResult cand_rep = report;
            TopoDS_Face cleaned = evaluate_patch_seams(cand_face, cand_rep);
            if (cleaned.IsNull()) {
                continue;
            }
            const bool is_better = !have_candidate ||
                (cand_rep.meets_requested && !best_report.meets_requested) ||
                (cand_rep.achieved_level > best_report.achieved_level) ||
                (cand_rep.achieved_level == best_report.achieved_level &&
                 cand_rep.max_normal_angle_deg < best_report.max_normal_angle_deg);
            if (is_better) {
                best_patch_face = cleaned;
                best_report = std::move(cand_rep);
                have_candidate = true;
            }
            if (best_report.meets_requested) {
                break;
            }
        }

        if (!have_candidate || best_patch_face.IsNull()) {
            report.achieved_level = 0;
            report.meets_requested = false;
            std::string diag_msg =
                "OCCT BRepOffsetAPI_MakeFilling konnte keine gueltige Patch-Flaeche an Stuetzflaeche F" +
                std::to_string(support_face_id) + " erzeugen";
            if (!last_occt_error.empty()) {
                diag_msg += " (" + last_occt_error + ")";
            }
            report.diagnostic = rust::String(diag_msg);
            return nullptr;
        }

        report = std::move(best_report);
        if (!report.meets_requested) {
            // STRICT FAIL-CLOSED: return nullptr solid while preserving full measured diagnostics in `report`.
            return nullptr;
        }

        // Thicken the verified patch face along outward support-aligned normal.
        TopoDS_Face patch_face = best_patch_face;
        BRepAdaptor_Surface asurf(patch_face, Standard_True);
        double umin = 0.0, umax = 0.0, vmin = 0.0, vmax = 0.0;
        BRepTools::UVBounds(patch_face, umin, umax, vmin, vmax);
        gp_Vec sum_n(0.0, 0.0, 0.0);
        if (std::isfinite(umin) && std::isfinite(umax) &&
            std::isfinite(vmin) && std::isfinite(vmax) &&
            (umax - umin) > 1e-9 && (vmax - vmin) > 1e-9) {
            for (int iu = 1; iu <= 4; ++iu) {
                double u = umin + (umax - umin) * (static_cast<double>(iu) / 5.0);
                for (int iv = 1; iv <= 4; ++iv) {
                    double v = vmin + (vmax - vmin) * (static_cast<double>(iv) / 5.0);
                    gp_Pnt p;
                    gp_Vec du, dv;
                    asurf.D1(u, v, p, du, dv);
                    gp_Vec n_uv = du.Crossed(dv);
                    if (patch_face.Orientation() == TopAbs_REVERSED) {
                        n_uv.Reverse();
                    }
                    double m = n_uv.Magnitude();
                    if (std::isfinite(m) && m > 1e-12) {
                        sum_n += n_uv * (1.0 / m);
                    }
                }
            }
        }
        gp_Vec mean_n = (sum_n.Magnitude() > 1e-6) ? sum_n.Normalized() : gp_Vec(0.0, 1.0, 0.0);
        gp_Vec supp_sum_n(0.0, 0.0, 0.0);
        auto accum_supp_normal = [&](const gp_Pnt2d& uv) {
            gp_Pnt sp;
            gp_Vec sdu, sdv;
            surf->D1(uv.X(), uv.Y(), sp, sdu, sdv);
            gp_Vec sn = sdu.Crossed(sdv);
            if (support_face_clean.Orientation() == TopAbs_REVERSED) {
                sn.Reverse();
            }
            double sm = sn.Magnitude();
            if (std::isfinite(sm) && sm > 1e-12) {
                supp_sum_n += sn * (1.0 / sm);
            }
        };
        for (const auto& uv_m : qualified_uv_mids) {
            accum_supp_normal(uv_m);
        }
        if (supp_sum_n.Magnitude() > 1e-6 && mean_n.Dot(supp_sum_n) < 0.0) {
            mean_n.Reverse();
        }
        const double overlap = std::min(0.015, thickness_mm * 0.05);
        gp_Trsf shift_in;
        shift_in.SetTranslation(mean_n * (-overlap));
        BRepBuilderAPI_Transform xf_patch(patch_face, shift_in, Standard_True);
        if (xf_patch.IsDone() && !xf_patch.Shape().IsNull()) {
            BRepPrimAPI_MakePrism prism(
                xf_patch.Shape(), mean_n * (thickness_mm + overlap), Standard_True);
            prism.Build();
            if (prism.IsDone() && !prism.Shape().IsNull()) {
                try {
                    return finalize_solid(prism.Shape(), "BoundaryPatchSupported");
                } catch (...) {
                }
            }
        }
        return thicken_curved_face_one_side(patch_face, thickness_mm);
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(
            std::string("E_OPERATION_FAILED|OCCT BoundaryPatchSupported error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error(
            "E_OPERATION_FAILED|Unknown C++ exception in make_supported_boundary_patch_verified");
    }
}

std::unique_ptr<ShapeHandle> make_g1_boundary_patch_on_face(
    const ShapeHandle& shape,
    uint32_t support_face_id,
    rust::Slice<const double> boundary_xyz,
    rust::Slice<const double> guide_xyz,
    double thickness_mm) {
    SurfaceSeamContinuityFfiResult rep{};
    auto solid = make_supported_boundary_patch_verified(
        shape,
        support_face_id,
        boundary_xyz,
        guide_xyz,
        thickness_mm,
        2,     // G1Tangent
        0.02,  // pos_tol_mm
        1.0,   // angle_tol_deg
        0.02,  // curvature_tol_inv_mm
        21,    // samples_per_edge
        rep);
    if (!solid || !rep.meets_requested) {
        const std::string detail = rep.diagnostic.empty()
            ? std::string("G1-Kontinuitaetsnachweis an Stuetzflaeche fehlgeschlagen")
            : std::string(rep.diagnostic.data(), rep.diagnostic.size());
        throw std::runtime_error("E_OPERATION_FAILED|" + detail);
    }
    return solid;
}

rust::Vec<double> project_curve_on_face_3d(
    const ShapeHandle& shape,
    uint32_t face_id,
    rust::Slice<const double> curve_xyz) {
    OcctScopedLock lock(g_occt_kernel_mutex, "ProjectCurveOnFace");
    if (shape.shape.IsNull()) {
        throw std::runtime_error("E_NULL_SHAPE|ProjectCurveOnFace: Quellgeometrie ist leer");
    }
    if (curve_xyz.size() < 6 || (curve_xyz.size() % 3) != 0) {
        throw std::runtime_error(
            "E_INVALID_INPUT|ProjectCurveOnFace requires at least 2 3D points");
    }
    try {
        TopTools_IndexedMapOfShape face_map;
        TopExp::MapShapes(shape.shape, TopAbs_FACE, face_map);
        if (face_id < 1 || face_id > static_cast<uint32_t>(face_map.Extent())) {
            throw std::runtime_error(
                "E_INVALID_INPUT|ProjectCurveOnFace face_id out of range");
        }
        TopoDS_Face raw_face = TopoDS::Face(face_map.FindKey(static_cast<int>(face_id)));
        TopoDS_Face face = bake_face_location_to_identity(raw_face);
        TopLoc_Location surf_loc;
        Handle(Geom_Surface) surf = BRep_Tool::Surface(face, surf_loc);
        if (!surf.IsNull() && !surf_loc.IsIdentity()) {
            Handle(Geom_Surface) xf_surf =
                Handle(Geom_Surface)::DownCast(surf->Transformed(surf_loc.Transformation()));
            if (!xf_surf.IsNull()) {
                surf = xf_surf;
            }
        }
        if (surf.IsNull()) {
            throw std::runtime_error("E_OPERATION_FAILED|ProjectCurveOnFace: null face surface");
        }

        const size_t n = curve_xyz.size() / 3;
        std::vector<gp_Pnt> raw_pts;
        raw_pts.reserve(n);
        for (size_t i = 0; i < n; ++i) {
            double x = curve_xyz[3 * i];
            double y = curve_xyz[3 * i + 1];
            double z = curve_xyz[3 * i + 2];
            if (!is_valid_coord(x) || !is_valid_coord(y) || !is_valid_coord(z)) {
                throw std::runtime_error(
                    "E_INVALID_INPUT|ProjectCurveOnFace contains non-finite coordinates");
            }
            raw_pts.emplace_back(x, y, z);
        }

        struct ProjSample {
            gp_Pnt p3d;
            bool inside = false;
        };
        BRepTopAdaptor_FClass2d fcls(face, Precision::PConfusion());
        auto project_and_classify = [&](const gp_Pnt& pt) -> ProjSample {
            GeomAPI_ProjectPointOnSurf proj(pt, surf);
            if (proj.NbPoints() < 1) {
                throw std::runtime_error(
                    "E_OPERATION_FAILED|ProjectCurveOnFace: point projection returned no solution");
            }
            Standard_Real u = 0.0, v = 0.0;
            proj.LowerDistanceParameters(u, v);
            TopAbs_State st = fcls.Perform(gp_Pnt2d(u, v), Standard_True);
            return ProjSample{proj.NearestPoint(), st != TopAbs_OUT};
        };

        auto bisect_crossing = [&](const gp_Pnt& p_in, const gp_Pnt& p_out) -> gp_Pnt {
            gp_Pnt lo = p_in;
            gp_Pnt hi = p_out;
            gp_Pnt best = project_and_classify(p_in).p3d;
            for (int iter = 0; iter < 16; ++iter) {
                gp_Pnt mid(
                    0.5 * (lo.X() + hi.X()),
                    0.5 * (lo.Y() + hi.Y()),
                    0.5 * (lo.Z() + hi.Z()));
                ProjSample ms = project_and_classify(mid);
                if (ms.inside) {
                    lo = mid;
                    best = ms.p3d;
                } else {
                    hi = mid;
                }
            }
            return best;
        };

        std::vector<ProjSample> samples(n);
        for (size_t i = 0; i < n; ++i) {
            samples[i] = project_and_classify(raw_pts[i]);
        }

        std::vector<gp_Pnt> accepted;
        accepted.reserve(n + 4);
        auto push_accepted = [&](const gp_Pnt& q) {
            if (accepted.empty() || accepted.back().Distance(q) > 1e-6) {
                accepted.push_back(q);
            }
        };

        for (size_t i = 0; i < n; ++i) {
            if (samples[i].inside) {
                if (i > 0 && !samples[i - 1].inside) {
                    push_accepted(bisect_crossing(raw_pts[i], raw_pts[i - 1]));
                }
                push_accepted(samples[i].p3d);
            } else if (i > 0) {
                if (samples[i - 1].inside) {
                    push_accepted(bisect_crossing(raw_pts[i - 1], raw_pts[i]));
                } else {
                    // Both endpoints project outside: probe interior subdivisions in case the
                    // segment passes across the trimmed face domain.
                    constexpr int kProbes = 16;
                    gp_Pnt prev_pt = raw_pts[i - 1];
                    ProjSample prev_s = samples[i - 1];
                    for (int p_idx = 1; p_idx <= kProbes; ++p_idx) {
                        double t = static_cast<double>(p_idx) / static_cast<double>(kProbes);
                        gp_Pnt cur_pt = (p_idx == kProbes)
                            ? raw_pts[i]
                            : gp_Pnt(
                                  raw_pts[i - 1].X() + t * (raw_pts[i].X() - raw_pts[i - 1].X()),
                                  raw_pts[i - 1].Y() + t * (raw_pts[i].Y() - raw_pts[i - 1].Y()),
                                  raw_pts[i - 1].Z() + t * (raw_pts[i].Z() - raw_pts[i - 1].Z()));
                        ProjSample cur_s =
                            (p_idx == kProbes) ? samples[i] : project_and_classify(cur_pt);
                        if (cur_s.inside && !prev_s.inside) {
                            push_accepted(bisect_crossing(cur_pt, prev_pt));
                            push_accepted(cur_s.p3d);
                        } else if (cur_s.inside) {
                            push_accepted(cur_s.p3d);
                        } else if (prev_s.inside) {
                            push_accepted(bisect_crossing(prev_pt, cur_pt));
                        }
                        prev_pt = cur_pt;
                        prev_s = cur_s;
                    }
                }
            }
        }

        if (accepted.size() < 2) {
            throw std::runtime_error(
                "E_OPERATION_FAILED|ProjectCurveOnFace: fewer than 2 points project inside the trimmed face boundary");
        }

        rust::Vec<double> out;
        out.reserve(accepted.size() * 3);
        for (const gp_Pnt& q : accepted) {
            out.push_back(q.X());
            out.push_back(q.Y());
            out.push_back(q.Z());
        }
        return out;
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(
            std::string("E_OPERATION_FAILED|OCCT ProjectCurveOnFace error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in project_curve_on_face_3d");
    }
}

std::unique_ptr<ShapeHandle> make_guide_loft_solid(
    rust::Slice<const double> start_loop_xyz,
    rust::Slice<const double> end_loop_xyz,
    rust::Slice<const double> guide_xyz,
    uint32_t num_sections,
    double twist_deg) {
    OcctScopedLock lock(g_occt_kernel_mutex, "GuideLoft");
    if (start_loop_xyz.size() < 9 || (start_loop_xyz.size() % 3) != 0 ||
        end_loop_xyz.size() < 9 || (end_loop_xyz.size() % 3) != 0 ||
        guide_xyz.size() < 6 || (guide_xyz.size() % 3) != 0) {
        throw std::runtime_error(
            "E_INVALID_INPUT|GuideLoft requires >=3 points per profile and >=2 guide points");
    }
    if (!std::isfinite(twist_deg) || std::abs(twist_deg) > 720.0) {
        throw std::runtime_error("E_INVALID_INPUT|GuideLoft twist_deg must be in [-720, 720]");
    }
    try {
        auto parse_pts = [](rust::Slice<const double> flat, bool closed_loop) -> std::vector<gp_Pnt> {
            const size_t n = flat.size() / 3;
            std::vector<gp_Pnt> res;
            res.reserve(n);
            for (size_t i = 0; i < n; ++i) {
                double x = flat[3 * i];
                double y = flat[3 * i + 1];
                double z = flat[3 * i + 2];
                if (!is_valid_coord(x) || !is_valid_coord(y) || !is_valid_coord(z)) {
                    throw std::runtime_error("E_INVALID_INPUT|GuideLoft non-finite coordinate");
                }
                gp_Pnt p(x, y, z);
                if (res.empty() || res.back().Distance(p) > 1e-5) {
                    res.push_back(p);
                }
            }
            if (closed_loop) {
                while (res.size() >= 2 && res.front().Distance(res.back()) <= 1e-5) {
                    res.pop_back();
                }
                if (res.size() < 3) {
                    throw std::runtime_error(
                        "E_INVALID_INPUT|GuideLoft profile requires >= 3 distinct points");
                }
            } else if (res.size() < 2) {
                throw std::runtime_error(
                    "E_INVALID_INPUT|GuideLoft guide requires >= 2 distinct points");
            }
            return res;
        };

        std::vector<gp_Pnt> loop_a = parse_pts(start_loop_xyz, true);
        std::vector<gp_Pnt> loop_b = parse_pts(end_loop_xyz, true);
        std::vector<gp_Pnt> guide_pts = parse_pts(guide_xyz, false);

        // Resample both closed loops to the same vertex count N for clean morphing
        const size_t n_verts = std::max(loop_a.size(), loop_b.size());
        auto resample_closed = [n_verts](const std::vector<gp_Pnt>& src) -> std::vector<gp_Pnt> {
            if (src.size() == n_verts) {
                return src;
            }
            std::vector<double> cum(src.size() + 1, 0.0);
            for (size_t i = 0; i < src.size(); ++i) {
                cum[i + 1] = cum[i] + src[i].Distance(src[(i + 1) % src.size()]);
            }
            double total = cum.back();
            if (total < 1e-6) {
                throw std::runtime_error("E_INVALID_INPUT|GuideLoft profile has zero perimeter");
            }
            std::vector<gp_Pnt> dst;
            dst.reserve(n_verts);
            for (size_t k = 0; k < n_verts; ++k) {
                double target = total * (static_cast<double>(k) / static_cast<double>(n_verts));
                size_t seg = 0;
                while (seg + 1 < src.size() && cum[seg + 1] < target) {
                    ++seg;
                }
                double seg_len = std::max(1e-9, cum[seg + 1] - cum[seg]);
                double u = std::clamp((target - cum[seg]) / seg_len, 0.0, 1.0);
                const gp_Pnt& p0 = src[seg];
                const gp_Pnt& p1 = src[(seg + 1) % src.size()];
                dst.emplace_back(
                    p0.X() + u * (p1.X() - p0.X()),
                    p0.Y() + u * (p1.Y() - p0.Y()),
                    p0.Z() + u * (p1.Z() - p0.Z()));
            }
            return dst;
        };

        std::vector<gp_Pnt> ra = resample_closed(loop_a);
        std::vector<gp_Pnt> rb = resample_closed(loop_b);
        auto centroid_of = [](const std::vector<gp_Pnt>& pts) -> gp_Pnt {
            double cx = 0.0, cy = 0.0, cz = 0.0;
            for (const auto& p : pts) {
                cx += p.X();
                cy += p.Y();
                cz += p.Z();
            }
            double inv = 1.0 / static_cast<double>(pts.size());
            return gp_Pnt(cx * inv, cy * inv, cz * inv);
        };
        gp_Pnt ca = centroid_of(ra);
        gp_Pnt cb = centroid_of(rb);

        // Build smooth C2 guide curve (BSpline for >=3 points; reject non-collinear fit failure)
        Handle(Geom_BSplineCurve) guide_bspline;
        if (guide_pts.size() >= 3) {
            try {
                Handle(TColgp_HArray1OfPnt) arr =
                    new TColgp_HArray1OfPnt(1, static_cast<Standard_Integer>(guide_pts.size()));
                for (size_t i = 0; i < guide_pts.size(); ++i) {
                    arr->SetValue(static_cast<Standard_Integer>(i + 1), guide_pts[i]);
                }
                GeomAPI_Interpolate interp(arr, Standard_False, 1e-5);
                interp.Perform();
                if (interp.IsDone()) {
                    guide_bspline = interp.Curve();
                }
            } catch (const Standard_Failure&) {
                guide_bspline.Nullify();
            }
            if (guide_bspline.IsNull()) {
                try {
                    TColgp_Array1OfPnt arr1(1, static_cast<Standard_Integer>(guide_pts.size()));
                    for (size_t i = 0; i < guide_pts.size(); ++i) {
                        arr1.SetValue(static_cast<Standard_Integer>(i + 1), guide_pts[i]);
                    }
                    GeomAPI_PointsToBSpline bsp(arr1, 2, 3, GeomAbs_C2, 1e-3);
                    if (bsp.IsDone()) {
                        guide_bspline = bsp.Curve();
                    } else {
                        GeomAPI_PointsToBSpline bsp_c1(arr1, 2, 3, GeomAbs_C1, 1e-2);
                        if (bsp_c1.IsDone()) {
                            guide_bspline = bsp_c1.Curve();
                        }
                    }
                } catch (const Standard_Failure&) {
                    guide_bspline.Nullify();
                }
            }
            if (guide_bspline.IsNull()) {
                gp_Vec chord(guide_pts.front(), guide_pts.back());
                bool collinear = false;
                if (chord.Magnitude() > 1e-6) {
                    gp_Vec cdir = chord.Normalized();
                    double max_dev = 0.0;
                    for (size_t i = 1; i + 1 < guide_pts.size(); ++i) {
                        gp_Vec rel(guide_pts.front(), guide_pts[i]);
                        double dev = rel.Crossed(cdir).Magnitude();
                        if (dev > max_dev) {
                            max_dev = dev;
                        }
                    }
                    collinear = (max_dev <= 1e-4);
                }
                if (!collinear) {
                    throw std::runtime_error(
                        "E_OPERATION_FAILED|OCCT GuideLoft failed to fit B-Spline through non-collinear guide points");
                }
            }
        }

        std::vector<double> guide_cum(guide_pts.size(), 0.0);
        for (size_t i = 1; i < guide_pts.size(); ++i) {
            guide_cum[i] = guide_cum[i - 1] + guide_pts[i - 1].Distance(guide_pts[i]);
        }
        if (guide_cum.back() < 1e-6) {
            throw std::runtime_error("E_INVALID_INPUT|GuideLoft guide curve has zero length");
        }

        auto eval_guide = [&](double t) -> std::pair<gp_Pnt, gp_Vec> {
            if (!guide_bspline.IsNull()) {
                double u0 = guide_bspline->FirstParameter();
                double u1 = guide_bspline->LastParameter();
                double u = u0 + t * (u1 - u0);
                gp_Pnt p;
                gp_Vec d1;
                guide_bspline->D1(u, p, d1);
                if (d1.Magnitude() < 1e-6) {
                    d1 = gp_Vec(guide_pts.front(), guide_pts.back());
                }
                if (d1.Magnitude() < 1e-6) {
                    d1 = gp_Vec(0.0, 1.0, 0.0);
                } else {
                    d1.Normalize();
                }
                return {p, d1};
            }
            double target = std::clamp(t, 0.0, 1.0) * guide_cum.back();
            size_t seg = 0;
            while (seg + 2 < guide_pts.size() && guide_cum[seg + 1] < target) {
                ++seg;
            }
            double seg_len = std::max(1e-9, guide_cum[seg + 1] - guide_cum[seg]);
            double u = std::clamp((target - guide_cum[seg]) / seg_len, 0.0, 1.0);
            const gp_Pnt& p0 = guide_pts[seg];
            const gp_Pnt& p1 = guide_pts[seg + 1];
            gp_Vec d(p0, p1);
            gp_Pnt p(
                p0.X() + u * d.X(),
                p0.Y() + u * d.Y(),
                p0.Z() + u * d.Z());
            if (d.Magnitude() < 1e-6) {
                d = gp_Vec(0.0, 1.0, 0.0);
            } else {
                d.Normalize();
            }
            return {p, d};
        };

        auto newell_normal = [](const std::vector<gp_Pnt>& loop, const gp_Pnt& ctr) -> gp_Vec {
            gp_Vec n(0.0, 0.0, 0.0);
            for (size_t i = 0; i < loop.size(); ++i) {
                gp_Vec u(ctr, loop[i]);
                gp_Vec v(ctr, loop[(i + 1) % loop.size()]);
                n += u.Crossed(v);
            }
            if (n.Magnitude() > 1e-9) {
                n.Normalize();
            }
            return n;
        };
        gp_Vec na = newell_normal(ra, ca);
        gp_Vec nb = newell_normal(rb, cb);

        const uint32_t n_sec = std::clamp<uint32_t>(num_sections, 3, 24);
        std::vector<gp_Pnt> g_pts(n_sec);
        std::vector<gp_Vec> g_tans(n_sec);
        double min_fixed_dot = 1.0;
        double min_tan_dot = 1.0;
        for (uint32_t s = 0; s < n_sec; ++s) {
            double t = static_cast<double>(s) / static_cast<double>(n_sec - 1);
            auto [gp, gt] = eval_guide(t);
            g_pts[s] = gp;
            g_tans[s] = gt;
            min_tan_dot = std::min(min_tan_dot, g_tans.front().Dot(gt));
            gp_Vec nf = na * (1.0 - t) + nb * t;
            if (nf.Magnitude() > 1e-6) {
                nf.Normalize();
                min_fixed_dot = std::min(min_fixed_dot, std::abs(nf.Dot(gt)));
            } else {
                min_fixed_dot = 0.0;
            }
        }
        // Also check intermediate tangents so symmetric S-curves / arches cannot hide >1-deg turns.
        for (uint32_t m = 1; m < 16; ++m) {
            gp_Vec gt = eval_guide(static_cast<double>(m) / 16.0).second;
            min_tan_dot = std::min(min_tan_dot, g_tans.front().Dot(gt));
        }

        // Always enable RMF parallel transport whenever the guide deviates by > 1 deg (cos 1 deg ~= 0.99985),
        // keeping sheared planar mode strictly for straight guides between parallel planar sections.
        const bool guide_is_curved = (min_tan_dot < 0.9998);
        const bool parallel_planar_sections =
            (na.Magnitude() > 0.5 && nb.Magnitude() > 0.5 && std::abs(na.Dot(nb)) > 0.9998);
        const bool use_parallel_transport =
            guide_is_curved || !parallel_planar_sections || (min_fixed_dot < 0.25);

        auto rotate_frame_minimal = [](const gp_Vec& from_n,
                                       const gp_Vec& to_n,
                                       gp_Vec& io_u,
                                       gp_Vec& io_v) {
            gp_Vec axis = from_n.Crossed(to_n);
            double sin_a = axis.Magnitude();
            double cos_a = std::clamp(from_n.Dot(to_n), -1.0, 1.0);
            if (sin_a > 1e-9) {
                double ang = std::atan2(sin_a, cos_a);
                gp_Trsf rot;
                rot.SetRotation(gp_Ax1(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(axis)), ang);
                io_u.Transform(rot);
                io_v.Transform(rot);
            } else if (cos_a < 0.0) {
                io_u.Reverse();
            }
            io_u = io_u - to_n * io_u.Dot(to_n);
            if (io_u.Magnitude() > 1e-9) {
                io_u.Normalize();
            }
            io_v = to_n.Crossed(io_u);
            if (io_v.Magnitude() > 1e-9) {
                io_v.Normalize();
            }
        };

        std::vector<gp_Vec> frame_u(n_sec);
        std::vector<gp_Vec> frame_v(n_sec);
        gp_Vec proj_ua, proj_va, proj_na;
        gp_Vec proj_ub, proj_vb, proj_nb;

        if (use_parallel_transport) {
            constexpr uint32_t kSubSteps = 8;
            gp_Vec cur_t = g_tans.front();
            gp_Vec ref_up =
                (std::abs(cur_t.Y()) < 0.9) ? gp_Vec(0.0, 1.0, 0.0) : gp_Vec(0.0, 0.0, 1.0);
            gp_Vec cur_u = ref_up.Crossed(cur_t);
            cur_u.Normalize();
            gp_Vec cur_v = cur_t.Crossed(cur_u);
            cur_v.Normalize();
            frame_u[0] = cur_u;
            frame_v[0] = cur_v;

            for (uint32_t s = 1; s < n_sec; ++s) {
                double t_prev = static_cast<double>(s - 1) / static_cast<double>(n_sec - 1);
                double t_next = static_cast<double>(s) / static_cast<double>(n_sec - 1);
                for (uint32_t sub = 1; sub <= kSubSteps; ++sub) {
                    double ts = t_prev + (t_next - t_prev) * (static_cast<double>(sub) / kSubSteps);
                    gp_Vec next_t = (sub == kSubSteps) ? g_tans[s] : eval_guide(ts).second;
                    rotate_frame_minimal(cur_t, next_t, cur_u, cur_v);
                    cur_t = next_t;
                }
                frame_u[s] = cur_u;
                frame_v[s] = cur_v;
            }

            // Map start_loop and end_loop into local 2D cross-section coordinates via minimal
            // rotation from guide tangents to each profile's plane normal so tilted input planes
            // preserve exact 2D profile dimensions and never flip across arches.
            proj_ua = frame_u.front();
            proj_va = frame_v.front();
            proj_na = g_tans.front();
            if (na.Magnitude() > 0.5) {
                gp_Vec na_aligned = (na.Dot(g_tans.front()) >= 0.0) ? na : -na;
                rotate_frame_minimal(g_tans.front(), na_aligned, proj_ua, proj_va);
                proj_na = na_aligned;
            }

            proj_ub = frame_u.back();
            proj_vb = frame_v.back();
            proj_nb = g_tans.back();
            if (nb.Magnitude() > 0.5) {
                gp_Vec nb_aligned = (nb.Dot(g_tans.back()) >= 0.0) ? nb : -nb;
                if (std::abs(nb.Dot(g_tans.back())) < 1e-3 && na.Magnitude() > 0.5) {
                    nb_aligned = (nb.Dot(na) >= 0.0) ? nb : -nb;
                }
                rotate_frame_minimal(g_tans.back(), nb_aligned, proj_ub, proj_vb);
                proj_nb = nb_aligned;
            }
        } else {
            // Straight guide between parallel planar sections: construct orthonormal basis in `na`.
            proj_na = (na.Dot(g_tans.front()) >= 0.0) ? na : -na;
            gp_Vec ref_up =
                (std::abs(proj_na.Y()) < 0.9) ? gp_Vec(0.0, 1.0, 0.0) : gp_Vec(0.0, 0.0, 1.0);
            proj_ua = ref_up.Crossed(proj_na).Normalized();
            proj_va = proj_na.Crossed(proj_ua).Normalized();
            proj_ub = proj_ua;
            proj_vb = proj_va;
            proj_nb = proj_na;
            for (uint32_t s = 0; s < n_sec; ++s) {
                frame_u[s] = proj_ua;
                frame_v[s] = proj_va;
            }
        }

        auto signed_area_2d = [&](const std::vector<gp_Pnt>& loop,
                                  const gp_Pnt& ctr,
                                  const gp_Vec& u_ax,
                                  const gp_Vec& v_ax) -> double {
            double area2 = 0.0;
            for (size_t i = 0; i < loop.size(); ++i) {
                gp_Vec d0(ctr, loop[i]);
                gp_Vec d1(ctr, loop[(i + 1) % loop.size()]);
                double x0 = d0.Dot(u_ax), y0 = d0.Dot(v_ax);
                double x1 = d1.Dot(u_ax), y1 = d1.Dot(v_ax);
                area2 += x0 * y1 - x1 * y0;
            }
            return 0.5 * area2;
        };

        // 1. Align CW/CCW loop winding so opposite-wound profiles never pinch to zero area at t=0.5.
        double area_a = signed_area_2d(ra, ca, proj_ua, proj_va);
        double area_b = signed_area_2d(rb, cb, proj_ub, proj_vb);
        if (area_a * area_b < 0.0 && rb.size() > 2) {
            std::reverse(rb.begin() + 1, rb.end());
        }

        // 2. Cyclically shift `rb` to minimize squared 2D vertex mismatch against `ra`.
        {
            size_t best_shift = 0;
            double best_cost = std::numeric_limits<double>::infinity();
            for (size_t sh = 0; sh < n_verts; ++sh) {
                double cost = 0.0;
                for (size_t k = 0; k < n_verts; ++k) {
                    gp_Vec oa(ca, ra[k]);
                    gp_Vec ob(cb, rb[(k + sh) % n_verts]);
                    double dx = oa.Dot(proj_ua) - ob.Dot(proj_ub);
                    double dy = oa.Dot(proj_va) - ob.Dot(proj_vb);
                    cost += dx * dx + dy * dy;
                }
                if (cost < best_cost) {
                    best_cost = cost;
                    best_shift = sh;
                }
            }
            if (best_shift > 0) {
                std::rotate(rb.begin(), rb.begin() + static_cast<std::ptrdiff_t>(best_shift), rb.end());
            }
        }

        BRepOffsetAPI_ThruSections loft(Standard_True, Standard_False, 1e-5);
        loft.CheckCompatibility(Standard_True);
        std::vector<TopoDS_Wire> section_wires;
        section_wires.reserve(n_sec);

        for (uint32_t s = 0; s < n_sec; ++s) {
            double t = static_cast<double>(s) / static_cast<double>(n_sec - 1);
            const gp_Pnt& g_pt = g_pts[s];
            const gp_Vec& sec_n = use_parallel_transport ? g_tans[s] : proj_na;
            double ang_rad = (twist_deg * t) * (M_PI / 180.0);
            const double c_ang = std::cos(ang_rad);
            const double s_ang = std::sin(ang_rad);

            BRepBuilderAPI_MakePolygon poly;
            for (size_t k = 0; k < n_verts; ++k) {
                gp_Vec off_a(ca, ra[k]);
                gp_Vec off_b(cb, rb[k]);
                double xa = off_a.Dot(proj_ua);
                double ya = off_a.Dot(proj_va);
                double za = off_a.Dot(proj_na);
                double xb = off_b.Dot(proj_ub);
                double yb = off_b.Dot(proj_vb);
                double zb = off_b.Dot(proj_nb);

                double lx = xa * (1.0 - t) + xb * t;
                double ly = ya * (1.0 - t) + yb * t;
                double lz = za * (1.0 - t) + zb * t;
                // Apply axial twist strictly inside the local 2D cross-section plane `(lx, ly)`.
                double lx_rot = lx * c_ang - ly * s_ang;
                double ly_rot = lx * s_ang + ly * c_ang;
                gp_Vec off = frame_u[s] * lx_rot + frame_v[s] * ly_rot + sec_n * lz;
                gp_Pnt pt(g_pt.X() + off.X(), g_pt.Y() + off.Y(), g_pt.Z() + off.Z());
                poly.Add(pt);
            }
            poly.Close();
            if (!poly.IsDone()) {
                throw std::runtime_error("E_OPERATION_FAILED|GuideLoft section polygon failed");
            }
            TopoDS_Wire w = poly.Wire();
            loft.AddWire(w);
            section_wires.push_back(w);
        }

        loft.Build();
        if (!loft.IsDone() || loft.Shape().IsNull()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT GuideLoft ThruSections failed");
        }
        Handle(BRepTools_History) fix_hist;
        auto res = finalize_solid(loft.Shape(), "GuideLoft", &fix_hist);
        attach_loft_history(*res, loft, section_wires, fix_hist);
        return res;
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(
            std::string("E_OPERATION_FAILED|OCCT GuideLoft error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in make_guide_loft_solid");
    }
}

std::unique_ptr<ShapeHandle> curve_driven_pattern_shape(
    const ShapeHandle& shape,
    rust::Slice<const double> curve_xyz,
    uint32_t count,
    bool align_tangent) {
    OcctScopedLock lock(g_occt_kernel_mutex, "CurveDrivenPattern");
    if (shape.shape.IsNull()) {
        throw std::runtime_error("E_NULL_SHAPE|CurveDrivenPattern: Quellgeometrie ist leer");
    }
    if (curve_xyz.size() < 6 || (curve_xyz.size() % 3) != 0) {
        throw std::runtime_error("E_INVALID_INPUT|CurveDrivenPattern requires >= 2 3D curve points");
    }
    if (count < 2 || count > 64) {
        throw std::runtime_error("E_INVALID_INPUT|CurveDrivenPattern count must be in [2, 64]");
    }
    try {
        const size_t n_pts = curve_xyz.size() / 3;
        std::vector<gp_Pnt> pts;
        pts.reserve(n_pts);
        for (size_t i = 0; i < n_pts; ++i) {
            double x = curve_xyz[3 * i];
            double y = curve_xyz[3 * i + 1];
            double z = curve_xyz[3 * i + 2];
            if (!is_valid_coord(x) || !is_valid_coord(y) || !is_valid_coord(z)) {
                throw std::runtime_error("E_INVALID_INPUT|CurveDrivenPattern non-finite curve");
            }
            gp_Pnt p(x, y, z);
            if (pts.empty() || pts.back().Distance(p) > 1e-5) {
                pts.push_back(p);
            }
        }
        if (pts.size() < 2) {
            throw std::runtime_error("E_INVALID_INPUT|CurveDrivenPattern requires >= 2 distinct pts");
        }

        // Smooth C2 BSpline if >= 3 points, with approximation & piecewise-polyline fallback
        Handle(Geom_BSplineCurve) bsp;
        if (pts.size() >= 3) {
            try {
                Handle(TColgp_HArray1OfPnt) arr =
                    new TColgp_HArray1OfPnt(1, static_cast<Standard_Integer>(pts.size()));
                for (size_t i = 0; i < pts.size(); ++i) {
                    arr->SetValue(static_cast<Standard_Integer>(i + 1), pts[i]);
                }
                GeomAPI_Interpolate interp(arr, Standard_False, 1e-5);
                interp.Perform();
                if (interp.IsDone()) {
                    bsp = interp.Curve();
                }
            } catch (const Standard_Failure&) {
                bsp.Nullify();
            }
            if (bsp.IsNull()) {
                try {
                    TColgp_Array1OfPnt arr1(1, static_cast<Standard_Integer>(pts.size()));
                    for (size_t i = 0; i < pts.size(); ++i) {
                        arr1.SetValue(static_cast<Standard_Integer>(i + 1), pts[i]);
                    }
                    GeomAPI_PointsToBSpline approx(arr1, 2, 3, GeomAbs_C2, 1e-3);
                    if (approx.IsDone()) {
                        bsp = approx.Curve();
                    }
                } catch (const Standard_Failure&) {
                    bsp.Nullify();
                }
            }
        }

        std::vector<double> cum_len(pts.size(), 0.0);
        for (size_t i = 1; i < pts.size(); ++i) {
            cum_len[i] = cum_len[i - 1] + pts[i - 1].Distance(pts[i]);
        }
        if (cum_len.back() < 1e-6) {
            throw std::runtime_error("E_INVALID_INPUT|CurveDrivenPattern curve has zero length");
        }

        auto sample_frame = [&](double t) -> std::pair<gp_Pnt, gp_Dir> {
            if (!bsp.IsNull()) {
                double u = bsp->FirstParameter() + t * (bsp->LastParameter() - bsp->FirstParameter());
                gp_Pnt p;
                gp_Vec d1;
                bsp->D1(u, p, d1);
                if (d1.Magnitude() <= 1e-6) {
                    d1 = gp_Vec(pts.front(), pts.back());
                }
                gp_Dir tan_dir = (d1.Magnitude() > 1e-6) ? gp_Dir(d1) : gp_Dir(1.0, 0.0, 0.0);
                return {p, tan_dir};
            }
            double target = std::clamp(t, 0.0, 1.0) * cum_len.back();
            size_t seg_idx = 0;
            while (seg_idx + 2 < pts.size() && cum_len[seg_idx + 1] < target) {
                ++seg_idx;
            }
            double seg_len = std::max(1e-9, cum_len[seg_idx + 1] - cum_len[seg_idx]);
            double u = std::clamp((target - cum_len[seg_idx]) / seg_len, 0.0, 1.0);
            const gp_Pnt& a = pts[seg_idx];
            const gp_Pnt& b = pts[seg_idx + 1];
            gp_Vec seg(a, b);
            gp_Pnt p(
                a.X() + u * seg.X(),
                a.Y() + u * seg.Y(),
                a.Z() + u * seg.Z());
            gp_Dir tan_dir = (seg.Magnitude() > 1e-6) ? gp_Dir(seg) : gp_Dir(1.0, 0.0, 0.0);
            return {p, tan_dir};
        };

        auto [p0, tan0] = sample_frame(0.0);
        gp_Dir up0 = (std::abs(tan0.Y()) < 0.9) ? gp_Dir(0.0, 1.0, 0.0) : gp_Dir(0.0, 0.0, 1.0);
        gp_Dir side0 = tan0.Crossed(up0);
        gp_Dir norm0 = side0.Crossed(tan0);
        gp_Ax3 src_ax(p0, norm0, tan0);

        // Parallel-transport the reference normal continuously along the curve so instances
        // never snap/flip when |tan.Y()| crosses 0.9.
        gp_Vec cur_tan(tan0);
        gp_Vec cur_norm(norm0);
        double prev_t = 0.0;
        constexpr uint32_t kSubSteps = 8;

        std::vector<TopoDS_Shape> instances;
        instances.reserve(static_cast<size_t>(count - 1));
        TopTools_ListOfShape tool_list;
        for (uint32_t k = 1; k < count; ++k) {
            double t = static_cast<double>(k) / static_cast<double>(count - 1);
            auto [pk, tank] = sample_frame(t);
            gp_Trsf trsf;
            if (align_tangent) {
                for (uint32_t sub = 1; sub <= kSubSteps; ++sub) {
                    double ts = prev_t + (t - prev_t) * (static_cast<double>(sub) / kSubSteps);
                    gp_Vec next_tan = (sub == kSubSteps) ? gp_Vec(tank) : gp_Vec(sample_frame(ts).second);
                    gp_Vec axis = cur_tan.Crossed(next_tan);
                    double sin_a = axis.Magnitude();
                    double cos_a = std::clamp(cur_tan.Dot(next_tan), -1.0, 1.0);
                    if (sin_a > 1e-9) {
                        double ang = std::atan2(sin_a, cos_a);
                        gp_Trsf rot;
                        rot.SetRotation(gp_Ax1(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(axis)), ang);
                        cur_norm.Transform(rot);
                    } else if (cos_a < 0.0) {
                        cur_norm.Reverse();
                    }
                    cur_norm = cur_norm - next_tan * cur_norm.Dot(next_tan);
                    if (cur_norm.Magnitude() > 1e-9) {
                        cur_norm.Normalize();
                    }
                    cur_tan = next_tan;
                }
                prev_t = t;
                gp_Ax3 dst_ax(pk, gp_Dir(cur_norm), tank);
                trsf.SetDisplacement(src_ax, dst_ax);
            } else {
                trsf.SetTranslation(gp_Vec(p0, pk));
            }
            BRepBuilderAPI_Transform xf(shape.shape, trsf, Standard_True);
            if (!xf.IsDone() || xf.Shape().IsNull()) {
                throw std::runtime_error(
                    "E_OPERATION_FAILED|CurveDrivenPattern transform failed at instance " +
                    std::to_string(k + 1));
            }
            instances.push_back(xf.Shape());
            tool_list.Append(xf.Shape());
        }

        // Single batch BRepAlgoAPI_Fuse with fuzzy fallback (1e-5 -> 1e-4 -> 5e-4),
        // ShapeUpgrade_UnifySameDomain, and merged BRepTools_History (FromInputA + patterned faces).
        return run_batch_boolean_with_healing<BRepAlgoAPI_Fuse>(
            shape.shape, tool_list, "CurveDrivenPattern");
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(
            std::string("E_OPERATION_FAILED|OCCT CurveDrivenPattern error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in curve_driven_pattern_shape");
    }
}

std::unique_ptr<ShapeHandle> make_loft_circles(
    double ox, double oy, double oz,
    double ux, double uy, double uz,
    double nx, double ny, double nz,
    rust::Slice<const double> heights,
    rust::Slice<const double> radii,
    bool ruled) {
    OcctScopedLock lock(g_occt_kernel_mutex, "LoftCircles");
    if (heights.size() < 2 || heights.size() != radii.size()) {
        throw std::runtime_error("E_INVALID_INPUT|Loft requires at least 2 matching height/radius sections");
    }
    if (!is_valid_coord(ox) || !is_valid_coord(oy) || !is_valid_coord(oz) ||
        !is_valid_dir(ux, uy, uz) || !is_valid_dir(nx, ny, nz)) {
        throw std::runtime_error("E_INVALID_INPUT|Loft plane frame is invalid");
    }
    try {
        BRepOffsetAPI_ThruSections loft(true, ruled, 1e-5);
        gp_Dir n_dir(nx, ny, nz);
        gp_Dir u_dir(ux, uy, uz);
        if (gp_Vec(n_dir).Crossed(gp_Vec(u_dir)).Magnitude() < 1e-6) {
            throw std::runtime_error("E_INVALID_INPUT|Loft plane frame U axis and normal are collinear");
        }
        std::vector<TopoDS_Wire> section_wires;
        section_wires.reserve(heights.size());
        for (size_t i = 0; i < heights.size(); ++i) {
            double h = heights[i];
            double r = radii[i];
            if (!is_valid_coord(h) || !is_valid_pos(r, 1e-4)) {
                throw std::runtime_error("E_INVALID_INPUT|Loft section height or radius is invalid");
            }
            gp_Pnt center(ox + n_dir.X() * h, oy + n_dir.Y() * h, oz + n_dir.Z() * h);
            gp_Ax2 ax2(center, n_dir, u_dir);
            gp_Circ circ(ax2, r);
            TopoDS_Edge edge = BRepBuilderAPI_MakeEdge(circ);
            TopoDS_Wire wire = BRepBuilderAPI_MakeWire(edge);
            loft.AddWire(wire);
            section_wires.push_back(wire);
        }
        loft.Build();
        if (!loft.IsDone()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT Loft (ThruSections) failed");
        }
        Handle(BRepTools_History) fix_hist;
        auto res = finalize_solid(loft.Shape(), "LoftCircles", &fix_hist);
        attach_loft_history(*res, loft, section_wires, fix_hist);
        return res;
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(std::string("E_OPERATION_FAILED|OCCT Loft error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in make_loft_circles");
    }
}

std::unique_ptr<ShapeHandle> mirror_shape(
    const ShapeHandle& shape,
    double ox, double oy, double oz,
    double nx, double ny, double nz,
    bool fuse_with_original) {
    OcctScopedLock lock(g_occt_kernel_mutex, "MirrorShape");
    if (shape.shape.IsNull()) {
        throw std::runtime_error("E_NULL_SHAPE|Mirror: Quellgeometrie ist leer");
    }
    if (!is_valid_coord(ox) || !is_valid_coord(oy) || !is_valid_coord(oz) ||
        !is_valid_dir(nx, ny, nz)) {
        throw std::runtime_error("E_INVALID_INPUT|Mirror plane origin or normal is invalid");
    }
    try {
        gp_Trsf trsf;
        gp_Ax2 mirror_plane(gp_Pnt(ox, oy, oz), gp_Dir(nx, ny, nz));
        trsf.SetMirror(mirror_plane);
        BRepBuilderAPI_Transform xform(shape.shape, trsf, true);
        if (!xform.IsDone() || xform.Shape().IsNull()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT Mirror transform failed");
        }
        TopoDS_Shape mirrored = xform.Shape();
        // Reflection has determinant -1 and can invert shell/solid orientation; fix orientation
        // before returning or fusing so volume is strictly positive and booleans do not invert.
        GProp_GProps mprops;
        BRepGProp::VolumeProperties(mirrored, mprops);
        Handle(BRepTools_History) pre_fix_hist;
        if (std::isfinite(mprops.Mass()) && mprops.Mass() < -1e-6) {
            const ShapeFixBudgetCpp mir_budget = compute_shape_fix_budget_for_shape(mirrored);
            const ShapePreservationSnapshotCpp pre_mir = capture_preservation_snapshot(mirrored, 1e-12);
            Handle(ShapeFix_Shape) fix = new ShapeFix_Shape(mirrored);
            apply_shape_fix_budget(fix, mir_budget);
            fix->Perform();
            if (!fix->Shape().IsNull()) {
                const ShapePreservationSnapshotCpp post_mir =
                    capture_preservation_snapshot(fix->Shape(), 1e-12);
                if (check_shape_preservation(pre_mir, post_mir, mir_budget.max_tol_mm, true) &&
                    post_mir.volume_mm3 > 1e-6) {
                    mirrored = fix->Shape();
                    BRepGProp::VolumeProperties(mirrored, mprops);
                    if (!fix->Context().IsNull()) {
                        pre_fix_hist = fix->Context()->History();
                    }
                }
            }
            if (std::isfinite(mprops.Mass()) && mprops.Mass() < -1e-6) {
                mirrored.Reverse();
            }
        }
        if (!fuse_with_original) {
            Handle(BRepTools_History) fin_fix_hist;
            auto res = finalize_solid(mirrored, "Mirror", &fin_fix_hist);
            Handle(BRepTools_History) combined_fix_hist = pre_fix_hist;
            if (!fin_fix_hist.IsNull()) {
                if (combined_fix_hist.IsNull()) {
                    combined_fix_hist = fin_fix_hist;
                } else {
                    Handle(BRepTools_History) merged = new BRepTools_History();
                    merged->Merge(combined_fix_hist);
                    merged->Merge(fin_fix_hist);
                    combined_fix_hist = merged;
                }
            }

            TopTools_IndexedMapOfShape in_faces, out_faces;
            TopExp::MapShapes(shape.shape, TopAbs_FACE, in_faces);
            TopExp::MapShapes(res->shape, TopAbs_FACE, out_faces);

            std::vector<bool> claimed_out(static_cast<size_t>(out_faces.Extent()) + 1, false);
            std::vector<bool> mapped_in(static_cast<size_t>(in_faces.Extent()) + 1, false);

            for (int i = 1; i <= in_faces.Extent(); ++i) {
                const TopoDS_Shape& in_f = in_faces(i);
                const TopTools_ListOfShape& mods = xform.Modified(in_f);
                std::vector<uint32_t> fids;
                if (!mods.IsEmpty()) {
                    for (TopTools_ListOfShape::Iterator it(mods); it.More(); it.Next()) {
                        collect_resolved_face_ids(it.Value(), out_faces, combined_fix_hist, fids);
                    }
                } else {
                    collect_resolved_face_ids(in_f, out_faces, combined_fix_hist, fids);
                }
                uint32_t split_idx = 0;
                for (uint32_t oid : fids) {
                    if (oid >= 1 && oid < claimed_out.size() && !claimed_out[oid]) {
                        claimed_out[oid] = true;
                        mapped_in[static_cast<size_t>(i)] = true;
                        res->face_history.push_back(
                            {oid, 7, static_cast<uint32_t>(i), split_idx++});
                    }
                }
            }

            // Geometric reflection fallback for any face rebuilt by ShapeFix_Shape outside
            // ShapeBuild_ReShape history: match reflected centroid, area, surface type, and normal.
            bool any_unmapped = false;
            for (int i = 1; i <= in_faces.Extent(); ++i) {
                if (!mapped_in[static_cast<size_t>(i)]) {
                    any_unmapped = true;
                    break;
                }
            }
            if (any_unmapped && !out_faces.IsEmpty()) {
                struct OutFaceSig {
                    gp_Pnt centroid;
                    double area = 0.0;
                    GeomAbs_SurfaceType stype = GeomAbs_OtherSurface;
                    bool has_normal = false;
                    gp_Vec normal;
                };
                auto compute_face_sig = [](const TopoDS_Face& f, bool apply_trsf, const gp_Trsf& t) -> OutFaceSig {
                    OutFaceSig sig;
                    GProp_GProps gp;
                    BRepGProp::SurfaceProperties(f, gp);
                    sig.centroid = apply_trsf ? gp.CentreOfMass().Transformed(t) : gp.CentreOfMass();
                    sig.area = std::abs(gp.Mass());
                    BRepAdaptor_Surface surf(f, Standard_False);
                    sig.stype = surf.GetType();
                    if (sig.stype == GeomAbs_Plane) {
                        gp_Vec nv(planar_face_outward_normal(f, surf));
                        if (apply_trsf) {
                            nv.Transform(t);
                        }
                        if (nv.Magnitude() > 1e-9) {
                            nv.Normalize();
                            sig.normal = nv;
                            sig.has_normal = true;
                        }
                    } else {
                        double u0 = 0.0, u1 = 0.0, v0 = 0.0, v1 = 0.0;
                        BRepTools::UVBounds(f, u0, u1, v0, v1);
                        if (std::isfinite(u0) && std::isfinite(u1) &&
                            std::isfinite(v0) && std::isfinite(v1)) {
                            gp_Pnt p_uv;
                            gp_Vec du, dv;
                            surf.D1(0.5 * (u0 + u1), 0.5 * (v0 + v1), p_uv, du, dv);
                            gp_Vec nv = du.Crossed(dv);
                            if (f.Orientation() == TopAbs_REVERSED) {
                                nv.Reverse();
                            }
                            if (apply_trsf) {
                                nv.Transform(t);
                            }
                            if (nv.Magnitude() > 1e-9) {
                                nv.Normalize();
                                sig.normal = nv;
                                sig.has_normal = true;
                            }
                        }
                    }
                    return sig;
                };

                gp_Trsf id_trsf;
                std::vector<OutFaceSig> out_sigs(static_cast<size_t>(out_faces.Extent()) + 1);
                for (int j = 1; j <= out_faces.Extent(); ++j) {
                    if (!claimed_out[static_cast<size_t>(j)]) {
                        out_sigs[static_cast<size_t>(j)] =
                            compute_face_sig(TopoDS::Face(out_faces(j)), false, id_trsf);
                    }
                }

                for (int i = 1; i <= in_faces.Extent(); ++i) {
                    if (mapped_in[static_cast<size_t>(i)]) {
                        continue;
                    }
                    OutFaceSig exp_sig =
                        compute_face_sig(TopoDS::Face(in_faces(i)), true, trsf);
                    uint32_t best_oid = 0;
                    double best_score = std::numeric_limits<double>::infinity();
                    for (int j = 1; j <= out_faces.Extent(); ++j) {
                        if (claimed_out[static_cast<size_t>(j)]) {
                            continue;
                        }
                        const OutFaceSig& cand = out_sigs[static_cast<size_t>(j)];
                        double d_c = exp_sig.centroid.Distance(cand.centroid);
                        double rel_a = std::abs(exp_sig.area - cand.area) /
                            std::max(1e-6, std::max(exp_sig.area, cand.area));
                        double type_pen = (exp_sig.stype == cand.stype) ? 0.0 : 50.0;
                        double norm_pen = 0.0;
                        if (exp_sig.has_normal && cand.has_normal) {
                            norm_pen = 5.0 * (1.0 - std::clamp(exp_sig.normal.Dot(cand.normal), -1.0, 1.0));
                        }
                        double score = d_c + 10.0 * rel_a + type_pen + norm_pen;
                        if (score < best_score) {
                            best_score = score;
                            best_oid = static_cast<uint32_t>(j);
                        }
                    }
                    if (best_oid >= 1) {
                        claimed_out[best_oid] = true;
                        mapped_in[static_cast<size_t>(i)] = true;
                        res->face_history.push_back(
                            {best_oid, 7, static_cast<uint32_t>(i), 0});
                    }
                }
            }
            return res;
        }
        return run_boolean_with_healing<BRepAlgoAPI_Fuse>(shape.shape, mirrored, "MirrorFuse");
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(std::string("E_OPERATION_FAILED|OCCT Mirror error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in mirror_shape");
    }
}

std::unique_ptr<ShapeHandle> make_sweep_pipe(
    rust::Slice<const double> spine_xyz,
    double profile_radius,
    double inner_radius) {
    OcctScopedLock lock(g_occt_kernel_mutex, "SweepPipe");
    size_t n_pts = spine_xyz.size() / 3;
    if (n_pts < 2 || (spine_xyz.size() % 3) != 0) {
        throw std::runtime_error("E_INVALID_INPUT|Sweep spine requires at least 2 3D points");
    }
    if (!is_valid_pos(profile_radius, 1e-4) || !std::isfinite(inner_radius) || inner_radius < 0.0) {
        throw std::runtime_error("E_INVALID_INPUT|Sweep profile radius must be finite and positive");
    }
    if (inner_radius > 0.0 && (inner_radius <= 0.1 || inner_radius >= profile_radius - 0.1)) {
        throw std::runtime_error(
            "E_INVALID_INPUT|Hollow sweep inner_radius must be > 0.1 mm and leave >= 0.1 mm wall thickness");
    }
    for (size_t i = 0; i < spine_xyz.size(); ++i) {
        if (!is_valid_coord(spine_xyz[i])) {
            throw std::runtime_error("E_INVALID_INPUT|Sweep spine contains non-finite coordinate");
        }
    }
    try {
        TopoDS_Edge spine_edge;
        TopoDS_Wire spine_wire;
        std::vector<gp_Pnt> clean_pts;
        clean_pts.reserve(n_pts);
        double spine_len = 0.0;
        for (size_t i = 0; i < n_pts; ++i) {
            gp_Pnt p(spine_xyz[3 * i], spine_xyz[3 * i + 1], spine_xyz[3 * i + 2]);
            if (clean_pts.empty() || clean_pts.back().Distance(p) >= 1e-5) {
                if (!clean_pts.empty()) {
                    spine_len += clean_pts.back().Distance(p);
                }
                clean_pts.push_back(p);
            }
        }
        if (clean_pts.size() < 2 || spine_len < 1e-4) {
            throw std::runtime_error("E_INVALID_INPUT|Sweep spine points are coincident");
        }

        gp_Pnt start_pt = clean_pts.front();
        gp_Pnt end_pt = clean_pts.back();
        gp_Vec start_tan;
        gp_Vec end_tan;

        if (clean_pts.size() == 2) {
            start_tan = gp_Vec(start_pt, end_pt);
            start_tan.Normalize();
            end_tan = start_tan;
            spine_edge = BRepBuilderAPI_MakeEdge(start_pt, end_pt);
            spine_wire = BRepBuilderAPI_MakeWire(spine_edge);
        } else {
            TColgp_Array1OfPnt arr(1, static_cast<int>(clean_pts.size()));
            for (size_t i = 0; i < clean_pts.size(); ++i) {
                arr.SetValue(static_cast<int>(i + 1), clean_pts[i]);
            }
            GeomAPI_PointsToBSpline bsp(arr, 2, 3, GeomAbs_C2, 1e-3);
            if (!bsp.IsDone()) {
                throw std::runtime_error("E_OPERATION_FAILED|OCCT BSpline spine fit failed");
            }
            Handle(Geom_BSplineCurve) curve = bsp.Curve();
            if (curve.IsNull()) {
                throw std::runtime_error("E_OPERATION_FAILED|OCCT BSpline spine curve is null");
            }
            curve->D1(curve->FirstParameter(), start_pt, start_tan);
            curve->D1(curve->LastParameter(), end_pt, end_tan);
            if (start_tan.Magnitude() < 1e-6) {
                start_tan = gp_Vec(clean_pts[0], clean_pts[1]);
            }
            if (end_tan.Magnitude() < 1e-6) {
                end_tan = gp_Vec(clean_pts[clean_pts.size() - 2], clean_pts.back());
            }
            start_tan.Normalize();
            end_tan.Normalize();
            spine_edge = BRepBuilderAPI_MakeEdge(curve);
            spine_wire = BRepBuilderAPI_MakeWire(spine_edge);
        }

        const bool is_closed_spine = (clean_pts.size() >= 3 && start_pt.Distance(end_pt) < 2e-5);

        gp_Ax2 profile_ax(start_pt, gp_Dir(start_tan));
        gp_Circ outer_circ(profile_ax, profile_radius);
        TopoDS_Wire outer_wire = BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(outer_circ));
        BRepBuilderAPI_MakeFace mk_face(outer_wire, true);
        if (!mk_face.IsDone()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT Sweep profile face failed");
        }

        BRepOffsetAPI_MakePipe pipe_outer(spine_wire, mk_face.Face());
        pipe_outer.Build();
        if (!pipe_outer.IsDone()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT MakePipe failed (check bend radius vs pipe diameter)");
        }
        TopoDS_Shape result = pipe_outer.Shape();

        if (inner_radius > 0.0) {
            bool hollow_ok = false;
            auto try_cut_inner = [&](const TopoDS_Wire& in_wire, const gp_Ax2& in_ax) -> bool {
                gp_Circ inner_circ(in_ax, inner_radius);
                TopoDS_Wire inner_prof_wire = BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(inner_circ));
                BRepBuilderAPI_MakeFace mk_in(inner_prof_wire, true);
                if (!mk_in.IsDone()) {
                    return false;
                }
                BRepOffsetAPI_MakePipe pipe_inner(in_wire, mk_in.Face());
                pipe_inner.Build();
                if (!pipe_inner.IsDone() || pipe_inner.Shape().IsNull()) {
                    return false;
                }
                TopoDS_Shape cut_res;
                if (run_single_boolean_nondestructive<BRepAlgoAPI_Cut>(
                        result, pipe_inner.Shape(), 1e-4, cut_res)) {
                    result = cut_res;
                    return true;
                }
                return false;
            };

            // First attempt (open spines only): G1-extended inner spine avoiding coplanar cap intersections.
            // Closed-loop spines have no end caps; extending them would self-intersect at the seam.
            if (!is_closed_spine) {
                double ext = std::min(1.0, std::max(0.1, 0.1 * spine_len));
                gp_Pnt start_ext = start_pt.Translated(-start_tan * ext);
                gp_Pnt end_ext = end_pt.Translated(end_tan * ext);
                try {
                    TopoDS_Wire ext_wire;
                    if (clean_pts.size() == 2) {
                        ext_wire = BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(start_ext, end_ext));
                    } else {
                        BRepBuilderAPI_MakeWire mk_ext;
                        mk_ext.Add(BRepBuilderAPI_MakeEdge(start_ext, start_pt));
                        mk_ext.Add(spine_edge);
                        mk_ext.Add(BRepBuilderAPI_MakeEdge(end_pt, end_ext));
                        if (mk_ext.IsDone()) {
                            ext_wire = mk_ext.Wire();
                        }
                    }
                    if (!ext_wire.IsNull()) {
                        gp_Ax2 ext_ax(start_ext, gp_Dir(start_tan));
                        hollow_ok = try_cut_inner(ext_wire, ext_ax);
                    }
                } catch (const Standard_Failure&) {
                    hollow_ok = false;
                }
            }

            // Second attempt (or primary for closed loops): exact spine wire with fuzzy boolean cut.
            if (!hollow_ok) {
                hollow_ok = try_cut_inner(spine_wire, profile_ax);
            }

            if (!hollow_ok) {
                throw std::runtime_error(
                    "E_OPERATION_FAILED|OCCT hollow sweep pipe cut failed (check inner_radius vs bend radius)");
            }
        }
        return finalize_solid(result, "SweepPipe");
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(std::string("E_OPERATION_FAILED|OCCT Sweep error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in make_sweep_pipe");
    }
}

std::unique_ptr<ShapeHandle> make_sweep_polygon(
    rust::Slice<const double> spine_xyz,
    rust::Slice<const double> profile_xy) {
    OcctScopedLock lock(g_occt_kernel_mutex, "SweepPolygon");
    size_t n_spine = spine_xyz.size() / 3;
    if (n_spine < 2 || (spine_xyz.size() % 3) != 0) {
        throw std::runtime_error("E_INVALID_INPUT|Sweep spine requires at least 2 3D points");
    }
    size_t n_prof = profile_xy.size() / 2;
    if (n_prof < 3 || (profile_xy.size() % 2) != 0) {
        throw std::runtime_error("E_INVALID_INPUT|Sweep polygon profile requires at least 3 2D points");
    }
    for (size_t i = 0; i < spine_xyz.size(); ++i) {
        if (!is_valid_coord(spine_xyz[i])) {
            throw std::runtime_error("E_INVALID_INPUT|Sweep spine contains non-finite coordinate");
        }
    }
    for (size_t i = 0; i < profile_xy.size(); ++i) {
        if (!is_valid_coord(profile_xy[i])) {
            throw std::runtime_error("E_INVALID_INPUT|Sweep profile contains non-finite coordinate");
        }
    }

    try {
        std::vector<gp_Pnt> clean_spine;
        clean_spine.reserve(n_spine);
        double spine_len = 0.0;
        for (size_t i = 0; i < n_spine; ++i) {
            gp_Pnt p(spine_xyz[3 * i], spine_xyz[3 * i + 1], spine_xyz[3 * i + 2]);
            if (clean_spine.empty() || clean_spine.back().Distance(p) >= 1e-5) {
                if (!clean_spine.empty()) {
                    spine_len += clean_spine.back().Distance(p);
                }
                clean_spine.push_back(p);
            }
        }
        if (clean_spine.size() < 2 || spine_len < 1e-4) {
            throw std::runtime_error("E_INVALID_INPUT|Sweep spine start and end points coincide");
        }

        std::vector<gp_Pnt2d> clean_prof;
        clean_prof.reserve(n_prof);
        for (size_t i = 0; i < n_prof; ++i) {
            gp_Pnt2d q(profile_xy[2 * i], profile_xy[2 * i + 1]);
            if (clean_prof.empty() || clean_prof.back().Distance(q) >= 1e-6) {
                clean_prof.push_back(q);
            }
        }
        while (clean_prof.size() >= 2 && clean_prof.front().Distance(clean_prof.back()) < 1e-6) {
            clean_prof.pop_back();
        }
        if (clean_prof.size() < 3) {
            throw std::runtime_error(
                "E_INVALID_INPUT|Sweep polygon profile requires at least 3 distinct 2D points");
        }

        TopoDS_Wire spine_wire;
        gp_Pnt start_pt = clean_spine.front();
        gp_Vec tangent;

        if (clean_spine.size() == 2) {
            tangent = gp_Vec(clean_spine[0], clean_spine[1]);
            TopoDS_Edge e = BRepBuilderAPI_MakeEdge(clean_spine[0], clean_spine[1]);
            spine_wire = BRepBuilderAPI_MakeWire(e);
        } else {
            TColgp_Array1OfPnt arr(1, static_cast<int>(clean_spine.size()));
            for (size_t i = 0; i < clean_spine.size(); ++i) {
                arr.SetValue(static_cast<int>(i + 1), clean_spine[i]);
            }
            GeomAPI_PointsToBSpline bsp(arr, 2, 3, GeomAbs_C2, 1e-3);
            if (!bsp.IsDone()) {
                throw std::runtime_error("E_OPERATION_FAILED|OCCT BSpline spine fit failed");
            }
            Handle(Geom_BSplineCurve) curve = bsp.Curve();
            if (curve.IsNull()) {
                throw std::runtime_error("E_OPERATION_FAILED|OCCT BSpline spine curve is null");
            }
            curve->D1(curve->FirstParameter(), start_pt, tangent);
            if (tangent.Magnitude() < 1e-6) {
                tangent = gp_Vec(clean_spine[0], clean_spine[1]);
            }
            TopoDS_Edge e = BRepBuilderAPI_MakeEdge(curve);
            spine_wire = BRepBuilderAPI_MakeWire(e);
        }

        if (tangent.Magnitude() < 1e-6) {
            tangent = gp_Vec(0.0, 1.0, 0.0);
        }
        gp_Ax2 profile_ax(start_pt, gp_Dir(tangent));
        gp_Vec u_vec(profile_ax.XDirection());
        gp_Vec v_vec(profile_ax.YDirection());

        BRepBuilderAPI_MakePolygon poly;
        for (const gp_Pnt2d& q : clean_prof) {
            gp_Pnt pt(
                start_pt.X() + q.X() * u_vec.X() + q.Y() * v_vec.X(),
                start_pt.Y() + q.X() * u_vec.Y() + q.Y() * v_vec.Y(),
                start_pt.Z() + q.X() * u_vec.Z() + q.Y() * v_vec.Z());
            poly.Add(pt);
        }
        poly.Close();
        if (!poly.IsDone()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT Sweep polygon profile wire failed");
        }
        TopoDS_Wire profile_wire = poly.Wire();

        BRepOffsetAPI_MakePipeShell pipe(spine_wire);
        pipe.SetMode(false); // Corrected Frenet prevents sudden twists on straight/inflected paths
        pipe.SetTransitionMode(BRepBuilderAPI_RightCorner);
        pipe.Add(profile_wire, false, true);
        if (!pipe.IsReady()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT MakePipeShell not ready");
        }
        pipe.Build();
        if (!pipe.IsDone()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT MakePipeShell failed (check bend radius vs profile size)");
        }
        if (!pipe.MakeSolid()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT MakePipeShell failed to build closed solid");
        }
        return finalize_solid(pipe.Shape(), "SweepPolygon");
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(std::string("E_OPERATION_FAILED|OCCT SweepPolygon error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in make_sweep_polygon");
    }
}

namespace {

struct SmoothBSplineSpine {
    TopoDS_Edge edge;
    TopoDS_Wire wire;
    gp_Pnt start_pt;
    gp_Pnt end_pt;
    gp_Vec start_tan;
    gp_Vec end_tan;
    double length = 0.0;
    bool is_closed = false;
    bool ok = false;
};

static SmoothBSplineSpine build_smooth_bspline_spine(const std::vector<gp_Pnt>& clean_pts, double chord_len) {
    SmoothBSplineSpine res;
    res.length = chord_len;
    if (clean_pts.size() < 3) {
        return res;
    }

    bool closed = (clean_pts.size() >= 4 && clean_pts.front().Distance(clean_pts.back()) < 2e-5);
    res.is_closed = closed;

    Handle(Geom_BSplineCurve) curve;
    // Primary: exact C2 interpolation through every 3D waypoint (zero kinks on helices & 3D splines).
    try {
        size_t fit_count = closed ? (clean_pts.size() - 1) : clean_pts.size();
        Handle(TColgp_HArray1OfPnt) h_pts = new TColgp_HArray1OfPnt(1, static_cast<int>(fit_count));
        for (size_t i = 0; i < fit_count; ++i) {
            h_pts->SetValue(static_cast<int>(i + 1), clean_pts[i]);
        }
        GeomAPI_Interpolate interp(h_pts, closed ? Standard_True : Standard_False, 1e-5);
        interp.Perform();
        if (interp.IsDone()) {
            curve = interp.Curve();
        }
    } catch (const Standard_Failure&) {
        curve.Nullify();
    }

    // Secondary: C2 B-Spline approximation via GeomAPI_PointsToBSpline.
    if (curve.IsNull()) {
        try {
            TColgp_Array1OfPnt arr(1, static_cast<int>(clean_pts.size()));
            for (size_t i = 0; i < clean_pts.size(); ++i) {
                arr.SetValue(static_cast<int>(i + 1), clean_pts[i]);
            }
            GeomAPI_PointsToBSpline bsp(arr, 3, 8, GeomAbs_C2, 1e-3);
            if (bsp.IsDone()) {
                curve = bsp.Curve();
            } else {
                GeomAPI_PointsToBSpline bsp_relaxed(arr, 2, 3, GeomAbs_C2, 1e-2);
                if (bsp_relaxed.IsDone()) {
                    curve = bsp_relaxed.Curve();
                }
            }
        } catch (const Standard_Failure&) {
            curve.Nullify();
        }
    }

    if (curve.IsNull()) {
        return res;
    }

    curve->D1(curve->FirstParameter(), res.start_pt, res.start_tan);
    curve->D1(curve->LastParameter(), res.end_pt, res.end_tan);
    if (res.start_tan.Magnitude() < 1e-6) {
        res.start_tan = gp_Vec(clean_pts[0], clean_pts[1]);
    }
    if (res.end_tan.Magnitude() < 1e-6) {
        res.end_tan = gp_Vec(clean_pts[clean_pts.size() - 2], clean_pts.back());
    }
    if (res.start_tan.Magnitude() < 1e-6 || res.end_tan.Magnitude() < 1e-6) {
        return res;
    }
    res.start_tan.Normalize();
    res.end_tan.Normalize();

    TopoDS_Edge edge = BRepBuilderAPI_MakeEdge(curve);
    BRepBuilderAPI_MakeWire mk_wire(edge);
    if (!mk_wire.IsDone()) {
        return res;
    }
    res.edge = edge;
    res.wire = mk_wire.Wire();
    res.ok = true;
    return res;
}

static bool sweep_profile_wire_pipeshell(
    const TopoDS_Wire& spine_wire,
    const TopoDS_Wire& profile_wire,
    bool allow_make_pipe_fallback,
    TopoDS_Shape& out_solid) {
    // Attempt 1: Corrected Frenet auxiliary frame (smooth on inflected 3D splines & helices).
    try {
        BRepOffsetAPI_MakePipeShell pipe(spine_wire);
        pipe.SetMode(false);
        pipe.SetTransitionMode(BRepBuilderAPI_RightCorner);
        pipe.Add(profile_wire, false, true);
        if (pipe.IsReady()) {
            pipe.Build();
            if (pipe.IsDone() && pipe.MakeSolid() && !pipe.Shape().IsNull()) {
                out_solid = pipe.Shape();
                return true;
            }
        }
    } catch (const Standard_Failure&) {
    }

    // Attempt 2: Pure Frenet frame.
    try {
        BRepOffsetAPI_MakePipeShell pipe(spine_wire);
        pipe.SetMode(true);
        pipe.SetTransitionMode(BRepBuilderAPI_RightCorner);
        pipe.Add(profile_wire, false, true);
        if (pipe.IsReady()) {
            pipe.Build();
            if (pipe.IsDone() && pipe.MakeSolid() && !pipe.Shape().IsNull()) {
                out_solid = pipe.Shape();
                return true;
            }
        }
    } catch (const Standard_Failure&) {
    }

    // Attempt 3 (optional): BRepOffsetAPI_MakePipe from planar profile face.
    if (allow_make_pipe_fallback) {
        try {
            BRepBuilderAPI_MakeFace mk_face(profile_wire, true);
            if (mk_face.IsDone()) {
                BRepOffsetAPI_MakePipe pipe(spine_wire, mk_face.Face());
                pipe.Build();
                if (pipe.IsDone() && !pipe.Shape().IsNull()) {
                    out_solid = pipe.Shape();
                    return true;
                }
            }
        } catch (const Standard_Failure&) {
        }
    }
    return false;
}

} // namespace

std::unique_ptr<ShapeHandle> make_sweep_pipe_bspline(
    rust::Slice<const double> flat_xyz,
    double outer_r,
    double inner_r) {
    OcctScopedLock lock(g_occt_kernel_mutex, "SweepPipeBSpline");
    size_t n_pts = flat_xyz.size() / 3;
    if (n_pts < 2 || (flat_xyz.size() % 3) != 0) {
        throw std::runtime_error("E_INVALID_INPUT|B-Spline sweep spine requires at least 2 3D points");
    }
    if (!is_valid_pos(outer_r, 1e-4) || !std::isfinite(inner_r) || inner_r < 0.0) {
        throw std::runtime_error("E_INVALID_INPUT|B-Spline sweep outer_r must be finite and positive");
    }
    if (inner_r > 0.0 && (inner_r <= 1e-3 || inner_r >= outer_r - 1e-3)) {
        throw std::runtime_error(
            "E_INVALID_INPUT|Hollow B-Spline sweep inner_r must be > 1e-3 and < outer_r - 1e-3");
    }
    for (size_t i = 0; i < flat_xyz.size(); ++i) {
        if (!is_valid_coord(flat_xyz[i])) {
            throw std::runtime_error("E_INVALID_INPUT|B-Spline sweep spine contains non-finite coordinate");
        }
    }

    try {
        std::vector<gp_Pnt> clean_pts;
        clean_pts.reserve(n_pts);
        double spine_len = 0.0;
        for (size_t i = 0; i < n_pts; ++i) {
            gp_Pnt p(flat_xyz[3 * i], flat_xyz[3 * i + 1], flat_xyz[3 * i + 2]);
            if (clean_pts.empty() || clean_pts.back().Distance(p) >= 2e-5) {
                if (!clean_pts.empty()) {
                    spine_len += clean_pts.back().Distance(p);
                }
                clean_pts.push_back(p);
            }
        }
        if (clean_pts.size() < 2 || spine_len < 1e-4) {
            throw std::runtime_error("E_INVALID_INPUT|B-Spline sweep spine points are coincident");
        }

        // Fall back cleanly to existing polyline/line sweep for 2-point segments or failed BSpline fit.
        SmoothBSplineSpine spine = build_smooth_bspline_spine(clean_pts, spine_len);
        if (!spine.ok) {
            return make_sweep_pipe(flat_xyz, outer_r, inner_r);
        }

        gp_Ax2 profile_ax(spine.start_pt, gp_Dir(spine.start_tan));
        gp_Circ outer_circ(profile_ax, outer_r);
        TopoDS_Wire outer_wire = BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(outer_circ));

        TopoDS_Shape result;
        if (!sweep_profile_wire_pipeshell(spine.wire, outer_wire, true, result)) {
            return make_sweep_pipe(flat_xyz, outer_r, inner_r);
        }
        if (shape_volume(result) < 0.0) {
            result.Reverse();
        }

        if (inner_r > 0.0) {
            bool hollow_ok = false;
            auto try_cut_inner = [&](const TopoDS_Wire& in_wire, const gp_Ax2& in_ax) -> bool {
                gp_Circ inner_circ(in_ax, inner_r);
                TopoDS_Wire inner_prof = BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(inner_circ));
                TopoDS_Shape inner_solid;
                if (!sweep_profile_wire_pipeshell(in_wire, inner_prof, true, inner_solid)) {
                    return false;
                }
                if (shape_volume(inner_solid) < 0.0) {
                    inner_solid.Reverse();
                }
                TopoDS_Shape cut_res;
                if (run_single_boolean_nondestructive<BRepAlgoAPI_Cut>(
                        result, inner_solid, 1e-4, cut_res)) {
                    result = cut_res;
                    return true;
                }
                return false;
            };

            if (!spine.is_closed) {
                double ext = std::min(1.0, std::max(0.1, 0.1 * spine.length));
                gp_Pnt start_ext = spine.start_pt.Translated(-spine.start_tan * ext);
                gp_Pnt end_ext = spine.end_pt.Translated(spine.end_tan * ext);
                try {
                    BRepBuilderAPI_MakeWire mk_ext;
                    mk_ext.Add(BRepBuilderAPI_MakeEdge(start_ext, spine.start_pt));
                    mk_ext.Add(spine.edge);
                    mk_ext.Add(BRepBuilderAPI_MakeEdge(spine.end_pt, end_ext));
                    if (mk_ext.IsDone()) {
                        gp_Ax2 ext_ax(start_ext, gp_Dir(spine.start_tan));
                        hollow_ok = try_cut_inner(mk_ext.Wire(), ext_ax);
                    }
                } catch (const Standard_Failure&) {
                    hollow_ok = false;
                }
            }
            if (!hollow_ok) {
                hollow_ok = try_cut_inner(spine.wire, profile_ax);
            }
            if (!hollow_ok) {
                throw std::runtime_error(
                    "E_OPERATION_FAILED|OCCT hollow B-Spline sweep pipe cut failed (check inner_r vs bend radius)");
            }
        }

        return finalize_solid(result, "SweepPipeBSpline");
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(
            std::string("E_OPERATION_FAILED|OCCT SweepPipeBSpline error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in make_sweep_pipe_bspline");
    }
}

std::unique_ptr<ShapeHandle> make_sweep_pipe_wire_segments(
    rust::Slice<const uint8_t> seg_types,
    rust::Slice<const double> seg_pts_xyz,
    double outer_radius,
    double inner_radius) {
    OcctScopedLock lock(g_occt_kernel_mutex, "SweepPipeWire");
    const size_t n_segs = seg_types.size();
    if (n_segs == 0 || seg_pts_xyz.size() != n_segs * 9) {
        throw std::runtime_error(
            "E_INVALID_INPUT|SweepPipeWireSegments requires non-empty segments with 9 coordinates each");
    }
    if (!is_valid_pos(outer_radius, 1e-4) || !std::isfinite(inner_radius) || inner_radius < 0.0) {
        throw std::runtime_error(
            "E_INVALID_INPUT|SweepPipeWireSegments outer_radius must be finite and positive");
    }
    if (inner_radius > 0.0 && (inner_radius <= 1e-3 || inner_radius >= outer_radius - 1e-3)) {
        throw std::runtime_error(
            "E_INVALID_INPUT|Hollow SweepPipeWireSegments inner_radius must be > 1e-3 and < outer_radius - 1e-3");
    }
    for (size_t i = 0; i < seg_pts_xyz.size(); ++i) {
        if (!is_valid_coord(seg_pts_xyz[i])) {
            throw std::runtime_error(
                "E_INVALID_INPUT|SweepPipeWireSegments contains non-finite coordinate");
        }
    }

    try {
        struct ParsedPipeSeg {
            uint8_t kind = 0;
            gp_Pnt p0;
            gp_Pnt pm;
            gp_Pnt p1;
            TopoDS_Edge edge;
            gp_Vec tan0;
            gp_Vec tan1;
        };

        std::vector<ParsedPipeSeg> segs;
        segs.reserve(n_segs);
        for (size_t i = 0; i < n_segs; ++i) {
            const size_t base = i * 9;
            gp_Pnt p0(seg_pts_xyz[base + 0], seg_pts_xyz[base + 1], seg_pts_xyz[base + 2]);
            gp_Pnt pm(seg_pts_xyz[base + 3], seg_pts_xyz[base + 4], seg_pts_xyz[base + 5]);
            gp_Pnt p1(seg_pts_xyz[base + 6], seg_pts_xyz[base + 7], seg_pts_xyz[base + 8]);

            if (!segs.empty()) {
                double gap = segs.back().p1.Distance(p0);
                if (gap > 1e-2) {
                    throw std::runtime_error(
                        "E_INVALID_INPUT|SweepPipeWireSegments centerline segments are disconnected");
                }
                p0 = segs.back().p1;
            }

            const uint8_t kind = seg_types[i];
            if (kind == 0) {
                double len = p0.Distance(p1);
                if (len < 1e-5) {
                    continue;
                }
                BRepBuilderAPI_MakeEdge mk_e(p0, p1);
                if (!mk_e.IsDone() || mk_e.Edge().IsNull()) {
                    throw std::runtime_error(
                        "E_OPERATION_FAILED|SweepPipeWireSegments line MakeEdge failed");
                }
                gp_Vec t = gp_Vec(p0, p1).Normalized();
                segs.push_back(ParsedPipeSeg{0, p0, pm, p1, mk_e.Edge(), t, t});
            } else if (kind == 1) {
                if (p0.Distance(pm) < 1e-5 || pm.Distance(p1) < 1e-5 || p0.Distance(p1) < 1e-5) {
                    if (p0.Distance(p1) >= 1e-5) {
                        BRepBuilderAPI_MakeEdge mk_e(p0, p1);
                        if (!mk_e.IsDone() || mk_e.Edge().IsNull()) {
                            throw std::runtime_error(
                                "E_OPERATION_FAILED|SweepPipeWireSegments fallback line MakeEdge failed");
                        }
                        gp_Vec t = gp_Vec(p0, p1).Normalized();
                        segs.push_back(ParsedPipeSeg{0, p0, pm, p1, mk_e.Edge(), t, t});
                    }
                    continue;
                }
                GC_MakeArcOfCircle mk_arc(p0, pm, p1);
                if (!mk_arc.IsDone() || mk_arc.Value().IsNull()) {
                    // Collinear 3 points -> exact straight line segment
                    BRepBuilderAPI_MakeEdge mk_e(p0, p1);
                    if (!mk_e.IsDone() || mk_e.Edge().IsNull()) {
                        throw std::runtime_error(
                            "E_OPERATION_FAILED|SweepPipeWireSegments arc/line MakeEdge failed");
                    }
                    gp_Vec t = gp_Vec(p0, p1).Normalized();
                    segs.push_back(ParsedPipeSeg{0, p0, pm, p1, mk_e.Edge(), t, t});
                    continue;
                }
                Handle(Geom_TrimmedCurve) arc_c = mk_arc.Value();
                BRepBuilderAPI_MakeEdge mk_e(arc_c);
                if (!mk_e.IsDone() || mk_e.Edge().IsNull()) {
                    throw std::runtime_error(
                        "E_OPERATION_FAILED|SweepPipeWireSegments circular arc MakeEdge failed");
                }
                gp_Pnt d_p0, d_p1;
                gp_Vec t0, t1;
                arc_c->D1(arc_c->FirstParameter(), d_p0, t0);
                arc_c->D1(arc_c->LastParameter(), d_p1, t1);
                if (t0.Magnitude() < 1e-9 || t1.Magnitude() < 1e-9) {
                    throw std::runtime_error(
                        "E_OPERATION_FAILED|SweepPipeWireSegments degenerate arc tangent");
                }
                t0.Normalize();
                t1.Normalize();
                segs.push_back(ParsedPipeSeg{1, p0, pm, p1, mk_e.Edge(), t0, t1});
            } else {
                throw std::runtime_error(
                    "E_INVALID_INPUT|SweepPipeWireSegments unknown segment type (expected 0=Line, 1=Arc3Pt)");
            }
        }

        if (segs.empty()) {
            throw std::runtime_error(
                "E_INVALID_INPUT|SweepPipeWireSegments centerline has zero length");
        }

        const gp_Pnt first_start = segs.front().p0;
        const gp_Pnt last_end = segs.back().p1;
        const gp_Vec first_tan = segs.front().tan0;
        const gp_Vec last_tan = segs.back().tan1;
        const bool is_closed = (segs.size() >= 2 && first_start.Distance(last_end) < 2e-5);

        BRepBuilderAPI_MakeWire mk_wire;
        for (const auto& s : segs) {
            mk_wire.Add(s.edge);
        }
        if (!mk_wire.IsDone() || mk_wire.Wire().IsNull()) {
            throw std::runtime_error(
                "E_OPERATION_FAILED|SweepPipeWireSegments MakeWire failed");
        }
        TopoDS_Wire spine_wire = mk_wire.Wire();

        auto sweep_pipe_shell_wire = [](const TopoDS_Wire& w,
                                        const TopoDS_Wire& prof,
                                        TopoDS_Shape& out_solid) -> bool {
            const BRepBuilderAPI_TransitionMode modes[2] = {
                BRepBuilderAPI_Transformed,
                BRepBuilderAPI_RightCorner,
            };
            for (BRepBuilderAPI_TransitionMode tm : modes) {
                for (int frenet = 0; frenet <= 1; ++frenet) {
                    try {
                        BRepOffsetAPI_MakePipeShell pipe(w);
                        pipe.SetMode(frenet != 0);
                        pipe.SetTransitionMode(tm);
                        pipe.Add(prof, Standard_False, Standard_True);
                        if (pipe.IsReady()) {
                            pipe.Build();
                            if (pipe.IsDone() && pipe.MakeSolid() && !pipe.Shape().IsNull()) {
                                out_solid = pipe.Shape();
                                return true;
                            }
                        }
                    } catch (const Standard_Failure&) {
                    }
                }
            }
            try {
                BRepBuilderAPI_MakeFace mk_f(prof, Standard_True);
                if (mk_f.IsDone()) {
                    BRepOffsetAPI_MakePipe mp(w, mk_f.Face());
                    mp.Build();
                    if (mp.IsDone() && !mp.Shape().IsNull()) {
                        out_solid = mp.Shape();
                        return true;
                    }
                }
            } catch (const Standard_Failure&) {
            }
            return false;
        };

        gp_Ax2 outer_ax(first_start, gp_Dir(first_tan));
        TopoDS_Wire outer_prof =
            BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Circ(outer_ax, outer_radius)));
        TopoDS_Shape outer_solid;
        if (!sweep_pipe_shell_wire(spine_wire, outer_prof, outer_solid)) {
            throw std::runtime_error(
                "E_OPERATION_FAILED|OCCT SweepPipeWireSegments MakePipeShell failed (check elbow radius vs outer_radius)");
        }
        if (shape_volume(outer_solid) < 0.0) {
            outer_solid.Reverse();
        }

        if (inner_radius <= 0.0) {
            return finalize_solid(outer_solid, "SweepPipeWireSegments");
        }

        TopoDS_Shape hollow_result;
        bool hollow_ok = false;

        auto try_inner_cut = [&](const TopoDS_Wire& in_w, const gp_Ax2& in_ax) -> bool {
            TopoDS_Wire inner_prof =
                BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Circ(in_ax, inner_radius)));
            TopoDS_Shape inner_solid;
            if (!sweep_pipe_shell_wire(in_w, inner_prof, inner_solid)) {
                return false;
            }
            if (shape_volume(inner_solid) < 0.0) {
                inner_solid.Reverse();
            }
            try {
                auto cut_handle = run_boolean_with_healing<BRepAlgoAPI_Cut>(
                    outer_solid, inner_solid, "SweepPipeWireCut");
                hollow_result = cut_handle->shape;
                return true;
            } catch (const OcctCancelledError&) {
                throw;
            } catch (...) {
                return false;
            }
        };

        if (!is_closed) {
            const double ext = 0.5 * outer_radius;
            const gp_Pnt start_ext = first_start.Translated(-first_tan * ext);
            const gp_Pnt end_ext = last_end.Translated(last_tan * ext);
            try {
                BRepBuilderAPI_MakeWire mk_ext;
                if (segs.size() == 1) {
                    if (segs[0].kind == 0) {
                        mk_ext.Add(BRepBuilderAPI_MakeEdge(start_ext, end_ext));
                    } else {
                        mk_ext.Add(BRepBuilderAPI_MakeEdge(start_ext, first_start));
                        mk_ext.Add(segs[0].edge);
                        mk_ext.Add(BRepBuilderAPI_MakeEdge(last_end, end_ext));
                    }
                } else {
                    if (segs.front().kind == 0) {
                        mk_ext.Add(BRepBuilderAPI_MakeEdge(start_ext, segs.front().p1));
                    } else {
                        mk_ext.Add(BRepBuilderAPI_MakeEdge(start_ext, first_start));
                        mk_ext.Add(segs.front().edge);
                    }
                    for (size_t i = 1; i + 1 < segs.size(); ++i) {
                        mk_ext.Add(segs[i].edge);
                    }
                    if (segs.back().kind == 0) {
                        mk_ext.Add(BRepBuilderAPI_MakeEdge(segs.back().p0, end_ext));
                    } else {
                        mk_ext.Add(segs.back().edge);
                        mk_ext.Add(BRepBuilderAPI_MakeEdge(last_end, end_ext));
                    }
                }
                if (mk_ext.IsDone() && !mk_ext.Wire().IsNull()) {
                    gp_Ax2 ext_ax(start_ext, gp_Dir(first_tan));
                    hollow_ok = try_inner_cut(mk_ext.Wire(), ext_ax);
                }
            } catch (const Standard_Failure&) {
                hollow_ok = false;
            }
        }

        if (!hollow_ok) {
            hollow_ok = try_inner_cut(spine_wire, outer_ax);
        }
        if (!hollow_ok || hollow_result.IsNull()) {
            throw std::runtime_error(
                "E_OPERATION_FAILED|OCCT SweepPipeWireSegments hollow bore boolean cut failed");
        }
        return finalize_solid(hollow_result, "SweepPipeWireSegments");
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(
            std::string("E_OPERATION_FAILED|OCCT SweepPipeWireSegments error: ") +
            occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in make_sweep_pipe_wire_segments");
    }
}

std::unique_ptr<ShapeHandle> make_sweep_polygon_bspline(
    rust::Slice<const double> flat_xyz,
    rust::Slice<const double> flat_profile_2d) {
    OcctScopedLock lock(g_occt_kernel_mutex, "SweepPolygonBSpline");
    size_t n_spine = flat_xyz.size() / 3;
    if (n_spine < 2 || (flat_xyz.size() % 3) != 0) {
        throw std::runtime_error("E_INVALID_INPUT|B-Spline polygon sweep spine requires at least 2 3D points");
    }
    size_t n_prof = flat_profile_2d.size() / 2;
    if (n_prof < 3 || (flat_profile_2d.size() % 2) != 0) {
        throw std::runtime_error("E_INVALID_INPUT|B-Spline polygon sweep profile requires at least 3 2D points");
    }
    for (size_t i = 0; i < flat_xyz.size(); ++i) {
        if (!is_valid_coord(flat_xyz[i])) {
            throw std::runtime_error("E_INVALID_INPUT|B-Spline polygon sweep spine contains non-finite coordinate");
        }
    }
    for (size_t i = 0; i < flat_profile_2d.size(); ++i) {
        if (!is_valid_coord(flat_profile_2d[i])) {
            throw std::runtime_error("E_INVALID_INPUT|B-Spline polygon sweep profile contains non-finite coordinate");
        }
    }

    try {
        std::vector<gp_Pnt> clean_pts;
        clean_pts.reserve(n_spine);
        double spine_len = 0.0;
        for (size_t i = 0; i < n_spine; ++i) {
            gp_Pnt p(flat_xyz[3 * i], flat_xyz[3 * i + 1], flat_xyz[3 * i + 2]);
            if (clean_pts.empty() || clean_pts.back().Distance(p) >= 2e-5) {
                if (!clean_pts.empty()) {
                    spine_len += clean_pts.back().Distance(p);
                }
                clean_pts.push_back(p);
            }
        }
        if (clean_pts.size() < 2 || spine_len < 1e-4) {
            throw std::runtime_error("E_INVALID_INPUT|B-Spline polygon sweep spine points are coincident");
        }

        SmoothBSplineSpine spine = build_smooth_bspline_spine(clean_pts, spine_len);
        if (!spine.ok) {
            return make_sweep_polygon(flat_xyz, flat_profile_2d);
        }

        gp_Ax2 profile_ax(spine.start_pt, gp_Dir(spine.start_tan));
        gp_Vec u_vec(profile_ax.XDirection());
        gp_Vec v_vec(profile_ax.YDirection());

        std::vector<gp_Pnt> prof_pts;
        prof_pts.reserve(n_prof);
        for (size_t i = 0; i < n_prof; ++i) {
            double x = flat_profile_2d[2 * i];
            double y = flat_profile_2d[2 * i + 1];
            gp_Pnt pt(
                spine.start_pt.X() + x * u_vec.X() + y * v_vec.X(),
                spine.start_pt.Y() + x * u_vec.Y() + y * v_vec.Y(),
                spine.start_pt.Z() + x * u_vec.Z() + y * v_vec.Z());
            if (prof_pts.empty() || prof_pts.back().Distance(pt) >= 1e-6) {
                prof_pts.push_back(pt);
            }
        }
        if (prof_pts.size() >= 2 && prof_pts.front().Distance(prof_pts.back()) < 1e-6) {
            prof_pts.pop_back();
        }
        if (prof_pts.size() < 3) {
            throw std::runtime_error("E_INVALID_INPUT|B-Spline polygon sweep profile requires at least 3 distinct 2D points");
        }

        BRepBuilderAPI_MakePolygon poly;
        for (const gp_Pnt& pt : prof_pts) {
            poly.Add(pt);
        }
        poly.Close();
        if (!poly.IsDone()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT B-Spline sweep polygon profile wire failed");
        }
        TopoDS_Wire profile_wire = poly.Wire();

        TopoDS_Shape result;
        if (!sweep_profile_wire_pipeshell(spine.wire, profile_wire, false, result)) {
            return make_sweep_polygon(flat_xyz, flat_profile_2d);
        }

        return finalize_solid(result, "SweepPolygonBSpline");
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(
            std::string("E_OPERATION_FAILED|OCCT SweepPolygonBSpline error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in make_sweep_polygon_bspline");
    }
}

std::unique_ptr<ShapeHandle> apply_draft_angle(
    const ShapeHandle& shape,
    double ox, double oy, double oz,
    double dx, double dy, double dz,
    double angle_deg) {
    OcctScopedLock lock(g_occt_kernel_mutex, "DraftAngle");
    if (shape.shape.IsNull()) {
        throw std::runtime_error("E_NULL_SHAPE|Draft: Quellgeometrie ist leer");
    }
    if (!std::isfinite(angle_deg) || std::abs(angle_deg) >= 85.0 ||
        !is_valid_coord(ox) || !is_valid_coord(oy) || !is_valid_coord(oz) ||
        !is_valid_dir(dx, dy, dz)) {
        throw std::runtime_error("E_INVALID_INPUT|Draft angle or neutral plane is invalid");
    }
    try {
        if (std::abs(angle_deg) < 0.05) {
            auto res = finalize_solid(shape.shape, "Draft");
            attach_identity_history(*res);
            return res;
        }
        gp_Dir pull_dir(dx, dy, dz);
        gp_Pln neutral_plane(gp_Pnt(ox, oy, oz), pull_dir);
        double rad = angle_deg * M_PI / 180.0;

        BRepOffsetAPI_DraftAngle draft(shape.shape);
        TopTools_IndexedMapOfShape face_map;
        TopExp::MapShapes(shape.shape, TopAbs_FACE, face_map);

        int added = 0;
        for (int i = 1; i <= face_map.Extent(); ++i) {
            const TopoDS_Face& f = TopoDS::Face(face_map(i));
            if (f.IsNull() || BRep_Tool::Surface(f).IsNull()) {
                continue;
            }
            BRepAdaptor_Surface surf(f, true);
            if (surf.GetType() == GeomAbs_Plane) {
                gp_Dir fn = surf.Plane().Axis().Direction();
                // Side walls have normal roughly perpendicular to pull direction
                if (std::abs(fn.Dot(pull_dir)) < 0.15) {
                    draft.Add(f, pull_dir, rad, neutral_plane);
                    if (draft.AddDone()) {
                        added++;
                    } else {
                        draft.Remove(f);
                    }
                }
            }
        }

        if (added == 0) {
            auto res = finalize_solid(shape.shape, "Draft");
            attach_identity_history(*res);
            return res;
        }
        draft.Build();
        if (!draft.IsDone() || draft.Shape().IsNull()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT DraftAngle failed — try smaller draft angle");
        }
        TopTools_ListOfShape draft_args;
        draft_args.Append(shape.shape);
        Handle(BRepTools_History) draft_hist = new BRepTools_History(draft_args, draft);
        Handle(BRepTools_History) fix_hist;
        auto res = finalize_solid(draft.Shape(), "Draft", &fix_hist);
        if (!fix_hist.IsNull()) {
            draft_hist->Merge(fix_hist);
        }
        attach_brep_tools_history(*res, shape.shape, TopoDS_Shape(), draft_hist);
        return res;
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(std::string("E_OPERATION_FAILED|OCCT Draft error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in apply_draft_angle");
    }
}

std::unique_ptr<ShapeHandle> linear_pattern_shape(
    const ShapeHandle& shape,
    uint32_t count_x,
    double spacing_x,
    uint32_t count_z,
    double spacing_z) {
    OcctScopedLock lock(g_occt_kernel_mutex, "LinearPattern");
    if (shape.shape.IsNull()) {
        throw std::runtime_error("E_NULL_SHAPE|LinearPattern: Quellgeometrie ist leer");
    }
    if (count_x == 0 || count_z == 0) {
        throw std::runtime_error("E_INVALID_INPUT|Linear pattern counts must be >= 1");
    }
    if (!is_valid_coord(spacing_x) || !is_valid_coord(spacing_z)) {
        throw std::runtime_error("E_INVALID_INPUT|Linear pattern spacing must be finite and in range");
    }
    uint64_t total_instances = static_cast<uint64_t>(count_x) * static_cast<uint64_t>(count_z);
    if (total_instances > 256) {
        throw std::runtime_error("E_INVALID_INPUT|Linear pattern exceeds safe limit of 256 instances");
    }
    try {
        if (count_x == 1 && count_z == 1) {
            auto res = finalize_solid(shape.shape, "LinearPattern");
            attach_identity_history(*res);
            return res;
        }
        std::vector<TopoDS_Shape> instances;
        instances.reserve(static_cast<size_t>(total_instances - 1));
        TopTools_ListOfShape tool_list;
        uint32_t instance_idx = 1;
        for (uint32_t ix = 0; ix < count_x; ++ix) {
            for (uint32_t iz = 0; iz < count_z; ++iz) {
                if (ix == 0 && iz == 0) continue;
                ++instance_idx;
                gp_Trsf trsf;
                trsf.SetTranslation(gp_Vec(ix * spacing_x, 0.0, iz * spacing_z));
                BRepBuilderAPI_Transform xf(shape.shape, trsf, true);
                if (!xf.IsDone() || xf.Shape().IsNull()) {
                    throw std::runtime_error(
                        "E_OPERATION_FAILED|LinearPattern transform failed at instance #" +
                        std::to_string(instance_idx));
                }
                instances.push_back(xf.Shape());
                tool_list.Append(xf.Shape());
            }
        }

        // Single-pass multi-body batch fuse first (policy-bounded fuzzy tolerance)
        const GeometryTolerancePolicyCpp pat_pol =
            compute_geometry_tolerance_policy(shape.shape, nullptr, &tool_list);
        const double pat_fuzzy = std::min(1e-4, pat_pol.max_allowed_fuzzy_mm);
        try {
            TopTools_ListOfShape args;
            args.Append(shape.shape);
            BRepAlgoAPI_Fuse batch_fuse;
            batch_fuse.SetArguments(args);
            batch_fuse.SetTools(tool_list);
            batch_fuse.SetNonDestructive(Standard_True);
            batch_fuse.SetRunParallel(Standard_True);
            batch_fuse.SetFuzzyValue(pat_fuzzy);
            batch_fuse.Build();
            if (batch_fuse.IsDone() && !batch_fuse.HasErrors() && !batch_fuse.Shape().IsNull()) {
                return finalize_boolean_result(
                    batch_fuse.Shape(),
                    "LinearPattern",
                    &shape.shape,
                    nullptr,
                    batch_fuse.History(),
                    &tool_list,
                    BooleanOpKindCpp::Fuse,
                    pat_fuzzy);
            }
        } catch (const Standard_Failure&) {
            // Fall back to strict sequential fuse below
        } catch (const std::exception&) {
            // Fall back to strict sequential fuse below
        }

        // Strict sequential fallback (aborts with explicit error if any instance fails)
        TopoDS_Shape acc = shape.shape;
        Handle(BRepTools_History) seq_hist = new BRepTools_History();
        for (size_t i = 0; i < instances.size(); ++i) {
            TopTools_ListOfShape args;
            args.Append(acc);
            TopTools_ListOfShape tools;
            tools.Append(instances[i]);
            BRepAlgoAPI_Fuse fuse;
            fuse.SetArguments(args);
            fuse.SetTools(tools);
            fuse.SetNonDestructive(Standard_True);
            fuse.SetRunParallel(Standard_True);
            fuse.SetFuzzyValue(pat_fuzzy);
            fuse.Build();
            if (!fuse.IsDone() || fuse.HasErrors() || fuse.Shape().IsNull()) {
                throw std::runtime_error(
                    "E_BOOLEAN_FAILED|LinearPattern boolean fuse failed at instance #" +
                    std::to_string(i + 2));
            }
            if (!fuse.History().IsNull()) {
                seq_hist->Merge(fuse.History());
            }
            acc = fuse.Shape();
        }
        return finalize_boolean_result(
            acc, "LinearPattern", &shape.shape, nullptr, seq_hist, &tool_list,
            BooleanOpKindCpp::Fuse, pat_fuzzy);
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(std::string("E_OPERATION_FAILED|OCCT LinearPattern error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in linear_pattern_shape");
    }
}

std::unique_ptr<ShapeHandle> circular_pattern_shape(
    const ShapeHandle& shape,
    double ax_ox, double ax_oy, double ax_oz,
    double ax_dx, double ax_dy, double ax_dz,
    uint32_t count,
    double total_angle_deg) {
    OcctScopedLock lock(g_occt_kernel_mutex, "CircularPattern");
    if (shape.shape.IsNull()) {
        throw std::runtime_error("E_NULL_SHAPE|CircularPattern: Quellgeometrie ist leer");
    }
    if (count == 0 || count > 256) {
        throw std::runtime_error("E_INVALID_INPUT|Circular pattern count must be between 1 and 256");
    }
    if (!is_valid_coord(ax_ox) || !is_valid_coord(ax_oy) || !is_valid_coord(ax_oz) ||
        !is_valid_dir(ax_dx, ax_dy, ax_dz) ||
        !std::isfinite(total_angle_deg) || std::abs(total_angle_deg) > 360.0) {
        throw std::runtime_error("E_INVALID_INPUT|Circular pattern axis or angle is invalid");
    }
    try {
        if (count == 1) {
            auto res = finalize_solid(shape.shape, "CircularPattern");
            attach_identity_history(*res);
            return res;
        }
        gp_Ax1 axis(gp_Pnt(ax_ox, ax_oy, ax_oz), gp_Dir(ax_dx, ax_dy, ax_dz));
        double denom = (std::abs(std::abs(total_angle_deg) - 360.0) > 1e-4 && count > 1)
            ? static_cast<double>(count - 1)
            : static_cast<double>(count);
        double step_rad = (total_angle_deg * M_PI / 180.0) / denom;

        std::vector<TopoDS_Shape> instances;
        instances.reserve(static_cast<size_t>(count - 1));
        TopTools_ListOfShape tool_list;
        for (uint32_t i = 1; i < count; ++i) {
            gp_Trsf trsf;
            trsf.SetRotation(axis, step_rad * static_cast<double>(i));
            BRepBuilderAPI_Transform xf(shape.shape, trsf, true);
            if (!xf.IsDone() || xf.Shape().IsNull()) {
                throw std::runtime_error(
                    "E_OPERATION_FAILED|CircularPattern transform failed at instance #" +
                    std::to_string(i + 1));
            }
            instances.push_back(xf.Shape());
            tool_list.Append(xf.Shape());
        }

        // Single-pass multi-body batch fuse first (policy-bounded fuzzy tolerance)
        const GeometryTolerancePolicyCpp cpat_pol =
            compute_geometry_tolerance_policy(shape.shape, nullptr, &tool_list);
        const double cpat_fuzzy = std::min(1e-4, cpat_pol.max_allowed_fuzzy_mm);
        try {
            TopTools_ListOfShape args;
            args.Append(shape.shape);
            BRepAlgoAPI_Fuse batch_fuse;
            batch_fuse.SetArguments(args);
            batch_fuse.SetTools(tool_list);
            batch_fuse.SetNonDestructive(Standard_True);
            batch_fuse.SetRunParallel(Standard_True);
            batch_fuse.SetFuzzyValue(cpat_fuzzy);
            batch_fuse.Build();
            if (batch_fuse.IsDone() && !batch_fuse.HasErrors() && !batch_fuse.Shape().IsNull()) {
                return finalize_boolean_result(
                    batch_fuse.Shape(),
                    "CircularPattern",
                    &shape.shape,
                    nullptr,
                    batch_fuse.History(),
                    &tool_list,
                    BooleanOpKindCpp::Fuse,
                    cpat_fuzzy);
            }
        } catch (const Standard_Failure&) {
            // Fall back to strict sequential fuse below
        } catch (const std::exception&) {
            // Fall back to strict sequential fuse below
        }

        // Strict sequential fallback (aborts with explicit error if any instance fails)
        TopoDS_Shape acc = shape.shape;
        Handle(BRepTools_History) seq_hist = new BRepTools_History();
        for (size_t i = 0; i < instances.size(); ++i) {
            TopTools_ListOfShape args;
            args.Append(acc);
            TopTools_ListOfShape tools;
            tools.Append(instances[i]);
            BRepAlgoAPI_Fuse fuse;
            fuse.SetArguments(args);
            fuse.SetTools(tools);
            fuse.SetNonDestructive(Standard_True);
            fuse.SetRunParallel(Standard_True);
            fuse.SetFuzzyValue(cpat_fuzzy);
            fuse.Build();
            if (!fuse.IsDone() || fuse.HasErrors() || fuse.Shape().IsNull()) {
                throw std::runtime_error(
                    "E_BOOLEAN_FAILED|CircularPattern boolean fuse failed at instance #" +
                    std::to_string(i + 2));
            }
            if (!fuse.History().IsNull()) {
                seq_hist->Merge(fuse.History());
            }
            acc = fuse.Shape();
        }
        return finalize_boolean_result(
            acc, "CircularPattern", &shape.shape, nullptr, seq_hist, &tool_list,
            BooleanOpKindCpp::Fuse, cpat_fuzzy);
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(std::string("E_OPERATION_FAILED|OCCT CircularPattern error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in circular_pattern_shape");
    }
}

std::unique_ptr<ShapeHandle> make_loft_polygons(
    rust::Slice<const uint32_t> section_point_counts,
    rust::Slice<const double> all_xyz,
    bool ruled) {
    OcctScopedLock lock(g_occt_kernel_mutex, "LoftPolygons");
    if (section_point_counts.size() < 2) {
        throw std::runtime_error("E_INVALID_INPUT|Multi-profile Loft requires at least 2 sections");
    }
    for (size_t i = 0; i < all_xyz.size(); ++i) {
        if (!is_valid_coord(all_xyz[i])) {
            throw std::runtime_error("E_INVALID_INPUT|Multi-profile Loft contains non-finite or out-of-range coordinate");
        }
    }
    try {
        BRepOffsetAPI_ThruSections loft(true, ruled, 1e-5);
        loft.CheckCompatibility(Standard_True);
        std::vector<TopoDS_Wire> section_wires;
        section_wires.reserve(section_point_counts.size());
        size_t offset = 0;
        const size_t total_pts = all_xyz.size() / 3;
        if ((all_xyz.size() % 3) != 0) {
            throw std::runtime_error("E_INVALID_INPUT|Invalid coordinate array length in Loft");
        }
        for (uint32_t cnt : section_point_counts) {
            size_t c = static_cast<size_t>(cnt);
            if (c < 3 || offset > total_pts || c > total_pts - offset) {
                throw std::runtime_error("E_INVALID_INPUT|Invalid section point count in Loft");
            }
            std::vector<gp_Pnt> sec_pts;
            sec_pts.reserve(c);
            for (size_t k = 0; k < c; ++k) {
                size_t idx = (offset + k) * 3;
                gp_Pnt cur(all_xyz[idx], all_xyz[idx + 1], all_xyz[idx + 2]);
                if (sec_pts.empty() || cur.Distance(sec_pts.back()) >= 1e-6) {
                    sec_pts.push_back(cur);
                }
            }
            while (sec_pts.size() >= 2 && sec_pts.front().Distance(sec_pts.back()) < 1e-6) {
                sec_pts.pop_back();
            }
            if (sec_pts.size() < 3) {
                throw std::runtime_error("E_INVALID_INPUT|Loft section has fewer than 3 distinct points");
            }
            BRepBuilderAPI_MakePolygon poly;
            for (const gp_Pnt& p : sec_pts) {
                poly.Add(p);
            }
            poly.Close();
            if (!poly.IsDone()) {
                throw std::runtime_error("E_OPERATION_FAILED|OCCT Loft section polygon failed");
            }
            TopoDS_Wire w = poly.Wire();
            loft.AddWire(w);
            section_wires.push_back(w);
            offset += c;
        }
        if (offset != total_pts) {
            throw std::runtime_error(
                "E_INVALID_INPUT|Loft section point counts do not match total coordinate count");
        }
        loft.Build();
        if (!loft.IsDone()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT Multi-profile Loft failed");
        }
        Handle(BRepTools_History) fix_hist;
        auto res = finalize_solid(loft.Shape(), "LoftPolygons", &fix_hist);
        attach_loft_history(*res, loft, section_wires, fix_hist);
        return res;
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(std::string("E_OPERATION_FAILED|OCCT Multi-Loft error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in make_loft_polygons");
    }
}

std::unique_ptr<ShapeHandle> copy_shape(const ShapeHandle& shape) {
    OcctScopedLock lock(g_occt_kernel_mutex, "CopyShape");
    if (shape.shape.IsNull()) {
        throw std::runtime_error("E_NULL_SHAPE|Copy: Quellgeometrie ist leer");
    }
    try {
        BRepBuilderAPI_Copy cp(shape.shape, true);
        if (!cp.IsDone() || cp.Shape().IsNull()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT Copy failed");
        }
        auto copy = std::make_unique<ShapeHandle>(cp.Shape());
        copy->face_history = shape.face_history;
        copy->deleted_a_faces = shape.deleted_a_faces;
        copy->deleted_b_faces = shape.deleted_b_faces;
        copy->boolean_recovery = shape.boolean_recovery;
        return copy;
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(std::string("E_OPERATION_FAILED|OCCT Copy error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in copy_shape");
    }
}

TessellationResult tessellate_shape(
    const ShapeHandle& shape,
    double linear_deflection,
    double angular_deflection) {
    try {
        if (occt_is_cancelled()) {
            return TessellationResult{};
        }
        OcctScopedLock lock(g_occt_kernel_mutex, "Tessellate");
        TessellationResult out;
        if (occt_is_cancelled() ||
            shape.shape.IsNull() ||
            !is_valid_pos(linear_deflection, 1e-6) ||
            !is_valid_pos(angular_deflection, 1e-6)) {
            return out;
        }
        // Purge any stale cached OCCT triangulation / edge polygons so re-tessellating
        // at a finer or coarser deflection always generates a fresh mesh at the exact request.
        BRepTools::Clean(shape.shape);
        IMeshTools_Parameters mesh_params;
        mesh_params.Deflection = linear_deflection;
        mesh_params.Angle = angular_deflection;
        mesh_params.MinSize = std::max(linear_deflection * 0.08, 1e-4);
        mesh_params.Relative = Standard_False;
        mesh_params.InParallel = Standard_True;
        mesh_params.InternalVerticesMode = Standard_True;
        mesh_params.ControlSurfaceDeflection = Standard_True;
        Handle(Message_ProgressIndicator) prog;
        BRepMesh_IncrementalMesh mesher(shape.shape, mesh_params, make_cancel_progress_range(prog));
        if (occt_is_cancelled()) {
            return out;
        }
        if (!mesher.IsDone()) {
            Handle(Message_ProgressIndicator) prog2;
            mesher.Perform(make_cancel_progress_range(prog2));
        }
        if (occt_is_cancelled()) {
            return out;
        }

        // Compute exact f64 world-space floating-origin anchor (B-Rep bounding-box center) BEFORE
        // converting any OCCT `gp_Pnt` vertex or edge polyline sample to `f32`, preserving
        // sub-micron local fidelity even at 100,000,000+ mm world coordinates.
        double origin_x = 0.0, origin_y = 0.0, origin_z = 0.0;
        {
            Bnd_Box sbox;
            BRepBndLib::AddOptimal(shape.shape, sbox, false, false);
            if (sbox.IsVoid()) {
                BRepBndLib::Add(shape.shape, sbox, false);
            }
            if (!sbox.IsVoid()) {
                double x0 = 0.0, y0 = 0.0, z0 = 0.0, x1 = 0.0, y1 = 0.0, z1 = 0.0;
                sbox.Get(x0, y0, z0, x1, y1, z1);
                if (std::isfinite(x0) && std::isfinite(x1) &&
                    std::isfinite(y0) && std::isfinite(y1) &&
                    std::isfinite(z0) && std::isfinite(z1)) {
                    origin_x = 0.5 * (x0 + x1);
                    origin_y = 0.5 * (y0 + y1);
                    origin_z = 0.5 * (z0 + z1);
                }
            }
        }
        out.origin_x = origin_x;
        out.origin_y = origin_y;
        out.origin_z = origin_z;

        TopTools_IndexedMapOfShape face_map;
        TopExp::MapShapes(shape.shape, TopAbs_FACE, face_map);

        for (int f_idx = 1; f_idx <= face_map.Extent(); ++f_idx) {
            if (occt_is_cancelled()) {
                return TessellationResult{};
            }
            const TopoDS_Face& face = TopoDS::Face(face_map(f_idx));
            TopLoc_Location loc;
            Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(face, loc);

            // Compute face metadata for inspection & Measure tool
            FaceMeta fmeta{};
            fmeta.id = static_cast<uint32_t>(f_idx);
            GProp_GProps sprops;
            BRepGProp::SurfaceProperties(face, sprops);
            fmeta.area = sprops.Mass();
            gp_Pnt com = sprops.CentreOfMass();
            fmeta.cx = static_cast<float>(com.X());
            fmeta.cy = static_cast<float>(com.Y());
            fmeta.cz = static_cast<float>(com.Z());
            fmeta.cx_f64 = com.X();
            fmeta.cy_f64 = com.Y();
            fmeta.cz_f64 = com.Z();
            fmeta.nx = 0.0f;
            fmeta.ny = 0.0f;
            fmeta.nz = 1.0f;
            fmeta.is_planar = false;
            fmeta.is_cylindrical = false;
            fmeta.is_internal = false;
            fmeta.radius = 0.0;
            fmeta.cyl_u_span_rad = 0.0;
            fmeta.cyl_v_span_mm = 0.0;
            fmeta.has_closed_circular_edge = false;
            fmeta.axis_ox = 0.0f;
            fmeta.axis_oy = 0.0f;
            fmeta.axis_oz = 0.0f;
            fmeta.axis_ox_f64 = 0.0;
            fmeta.axis_oy_f64 = 0.0;
            fmeta.axis_oz_f64 = 0.0;
            fmeta.surface_type = 6;
            Bnd_Box fbox;
            BRepBndLib::Add(face, fbox, false);
            if (!fbox.IsVoid()) {
                double x0, y0, z0, x1, y1, z1;
                fbox.Get(x0, y0, z0, x1, y1, z1);
                fmeta.bmin_x = static_cast<float>(x0);
                fmeta.bmin_y = static_cast<float>(y0);
                fmeta.bmin_z = static_cast<float>(z0);
                fmeta.bmax_x = static_cast<float>(x1);
                fmeta.bmax_y = static_cast<float>(y1);
                fmeta.bmax_z = static_cast<float>(z1);
                fmeta.bmin_x_f64 = x0;
                fmeta.bmin_y_f64 = y0;
                fmeta.bmin_z_f64 = z0;
                fmeta.bmax_x_f64 = x1;
                fmeta.bmax_y_f64 = y1;
                fmeta.bmax_z_f64 = z1;
            }

            BRepAdaptor_Surface surf(face, true);
            switch (surf.GetType()) {
                case GeomAbs_Plane: fmeta.surface_type = 0; break;
                case GeomAbs_Cylinder: fmeta.surface_type = 1; break;
                case GeomAbs_Cone: fmeta.surface_type = 2; break;
                case GeomAbs_Sphere: fmeta.surface_type = 3; break;
                case GeomAbs_Torus: fmeta.surface_type = 4; break;
                case GeomAbs_BSplineSurface:
                case GeomAbs_BezierSurface: fmeta.surface_type = 5; break;
                default: fmeta.surface_type = 6; break;
            }
            if (surf.GetType() == GeomAbs_Plane) {
                fmeta.is_planar = true;
                gp_Dir dir = planar_face_outward_normal(face, surf);
                fmeta.nx = static_cast<float>(dir.X());
                fmeta.ny = static_cast<float>(dir.Y());
                fmeta.nz = static_cast<float>(dir.Z());
            } else if (surf.GetType() == GeomAbs_Cylinder) {
                fmeta.is_cylindrical = true;
                gp_Cylinder cyl = surf.Cylinder();
                fmeta.radius = cyl.Radius();
                gp_Dir dir = cyl.Axis().Direction();
                fmeta.nx = static_cast<float>(dir.X());
                fmeta.ny = static_cast<float>(dir.Y());
                fmeta.nz = static_cast<float>(dir.Z());

                gp_Pnt axis_loc = cyl.Location();
                gp_Vec ax_vec(dir);
                double axial_proj = gp_Vec(axis_loc, com).Dot(ax_vec);
                gp_Pnt axis_mid(
                    axis_loc.X() + ax_vec.X() * axial_proj,
                    axis_loc.Y() + ax_vec.Y() * axial_proj,
                    axis_loc.Z() + ax_vec.Z() * axial_proj);
                fmeta.axis_ox = static_cast<float>(axis_mid.X());
                fmeta.axis_oy = static_cast<float>(axis_mid.Y());
                fmeta.axis_oz = static_cast<float>(axis_mid.Z());
                fmeta.axis_ox_f64 = axis_mid.X();
                fmeta.axis_oy_f64 = axis_mid.Y();
                fmeta.axis_oz_f64 = axis_mid.Z();

                double umin = 0.0, umax = 0.0, vmin = 0.0, vmax = 0.0;
                BRepTools::UVBounds(face, umin, umax, vmin, vmax);
                if (std::isfinite(umin) && std::isfinite(umax) &&
                    std::isfinite(vmin) && std::isfinite(vmax)) {
                    const double du_span = std::abs(umax - umin);
                    const double dv_span = std::abs(vmax - vmin);
                    fmeta.cyl_u_span_rad = std::min(du_span, 2.0 * M_PI);
                    fmeta.cyl_v_span_mm = dv_span;
                    double umid = 0.5 * (umin + umax);
                    double vmid = 0.5 * (vmin + vmax);
                    try {
                        gp_Pnt pt_mid;
                        gp_Vec du, dv;
                        surf.D1(umid, vmid, pt_mid, du, dv);
                        gp_Vec n_surf = du.Crossed(dv);
                        if (face.Orientation() == TopAbs_REVERSED) {
                            n_surf.Reverse();
                        }
                        gp_Vec rel(axis_loc, pt_mid);
                        gp_Vec radial = rel - ax_vec * rel.Dot(ax_vec);
                        double n_mag = n_surf.Magnitude();
                        double r_mag = radial.Magnitude();
                        if (std::isfinite(n_mag) && n_mag > 1e-12 &&
                            std::isfinite(r_mag) && r_mag > 1e-12) {
                            fmeta.is_internal = (n_surf.Dot(radial) < 0.0);
                        }
                    } catch (const Standard_Failure&) {
                    }
                }
                // Exact topological check: does this cylinder face possess a closed coaxial circular
                // boundary edge (>= 355 deg) or coaxial circular arcs on the same end (>= 190 deg)?
                try {
                    double max_single_circ_rad = 0.0;
                    for (TopExp_Explorer eexp(face, TopAbs_EDGE); eexp.More(); eexp.Next()) {
                        const TopoDS_Edge& te = TopoDS::Edge(eexp.Current());
                        if (BRep_Tool::Degenerated(te)) {
                            continue;
                        }
                        BRepAdaptor_Curve ac(te);
                        if (ac.GetType() != GeomAbs_Circle) {
                            continue;
                        }
                        gp_Circ circ = ac.Circle();
                        const double r_diff = std::abs(circ.Radius() - cyl.Radius());
                        const double dir_dot = std::abs(
                            gp_Vec(circ.Axis().Direction()).Dot(ax_vec));
                        if (r_diff <= std::max(0.05, 0.02 * cyl.Radius()) && dir_dot > 0.995) {
                            const double e_span = std::abs(ac.LastParameter() - ac.FirstParameter());
                            if (std::isfinite(e_span)) {
                                max_single_circ_rad = std::max(max_single_circ_rad, e_span);
                            }
                        }
                    }
                    fmeta.has_closed_circular_edge = (max_single_circ_rad >= (355.0 * M_PI / 180.0));
                } catch (const Standard_Failure&) {
                }
            } else if (surf.GetType() == GeomAbs_Cone) {
                gp_Dir dir = surf.Cone().Axis().Direction();
                fmeta.nx = static_cast<float>(dir.X());
                fmeta.ny = static_cast<float>(dir.Y());
                fmeta.nz = static_cast<float>(dir.Z());
            } else if (surf.GetType() == GeomAbs_Torus) {
                gp_Dir dir = surf.Torus().Axis().Direction();
                fmeta.nx = static_cast<float>(dir.X());
                fmeta.ny = static_cast<float>(dir.Y());
                fmeta.nz = static_cast<float>(dir.Z());
            }
            out.faces.push_back(fmeta);

            if (tri.IsNull()) {
                continue;
            }

            const gp_Trsf& trsf = loc.Transformation();
            bool reversed = (face.Orientation() == TopAbs_REVERSED);
            BRepGProp_Face gprop_face(face);
            bool has_uv = tri->HasUVNodes();

            uint32_t base_vert = static_cast<uint32_t>(out.positions.size() / 3);
            int nb_nodes = tri->NbNodes();
            std::vector<gp_Pnt> face_pts;
            face_pts.reserve(static_cast<size_t>(nb_nodes));
            std::vector<uint8_t> needs_fallback(static_cast<size_t>(nb_nodes), 0);
            bool any_fallback = false;

            for (int n = 1; n <= nb_nodes; ++n) {
                gp_Pnt p = tri->Node(n).Transformed(trsf);
                if (!std::isfinite(p.X()) || !std::isfinite(p.Y()) || !std::isfinite(p.Z())) {
                    p = gp_Pnt(0.0, 0.0, 0.0);
                }
                face_pts.push_back(p);
                out.positions.push_back(static_cast<float>(p.X()));
                out.positions.push_back(static_cast<float>(p.Y()));
                out.positions.push_back(static_cast<float>(p.Z()));
                out.local_positions.push_back(static_cast<float>(p.X() - origin_x));
                out.local_positions.push_back(static_cast<float>(p.Y() - origin_y));
                out.local_positions.push_back(static_cast<float>(p.Z() - origin_z));

                gp_Vec norm(0.0, 0.0, 1.0);
                bool valid_norm = false;
                if (has_uv) {
                    try {
                        gp_Pnt2d uv = tri->UVNode(n);
                        if (std::isfinite(uv.X()) && std::isfinite(uv.Y())) {
                            gp_Pnt dummy_p;
                            gprop_face.Normal(uv.X(), uv.Y(), dummy_p, norm);
                            double mag = norm.Magnitude();
                            if (std::isfinite(mag) && mag > 1e-12 &&
                                std::isfinite(norm.X()) && std::isfinite(norm.Y()) && std::isfinite(norm.Z())) {
                                norm /= mag;
                                valid_norm = true;
                            }
                        }
                    } catch (const Standard_Failure&) {
                        valid_norm = false;
                    }
                }
                if (!valid_norm && fmeta.is_planar) {
                    norm.SetCoord(fmeta.nx, fmeta.ny, fmeta.nz);
                    valid_norm = true;
                }
                if (!valid_norm) {
                    needs_fallback[static_cast<size_t>(n - 1)] = 1;
                    any_fallback = true;
                }
                out.normals.push_back(static_cast<float>(norm.X()));
                out.normals.push_back(static_cast<float>(norm.Y()));
                out.normals.push_back(static_cast<float>(norm.Z()));
                out.vert_face_ids.push_back(static_cast<uint32_t>(f_idx));
            }

            std::vector<gp_Vec> fallback_accum;
            if (any_fallback) {
                fallback_accum.assign(static_cast<size_t>(nb_nodes), gp_Vec(0.0, 0.0, 0.0));
            }

            int nb_tris = tri->NbTriangles();
            for (int t = 1; t <= nb_tris; ++t) {
                int i1, i2, i3;
                tri->Triangle(t).Get(i1, i2, i3);
                if (i1 < 1 || i1 > nb_nodes ||
                    i2 < 1 || i2 > nb_nodes ||
                    i3 < 1 || i3 > nb_nodes) {
                    continue;
                }
                if (reversed) {
                    std::swap(i2, i3);
                }
                if (any_fallback &&
                    (needs_fallback[static_cast<size_t>(i1 - 1)] ||
                     needs_fallback[static_cast<size_t>(i2 - 1)] ||
                     needs_fallback[static_cast<size_t>(i3 - 1)])) {
                    const gp_Pnt& p1 = face_pts[static_cast<size_t>(i1 - 1)];
                    const gp_Pnt& p2 = face_pts[static_cast<size_t>(i2 - 1)];
                    const gp_Pnt& p3 = face_pts[static_cast<size_t>(i3 - 1)];
                    gp_Vec e1(p1, p2);
                    gp_Vec e2(p1, p3);
                    gp_Vec tn = e1.Crossed(e2);
                    if (std::isfinite(tn.Magnitude()) && tn.Magnitude() > 1e-18) {
                        if (needs_fallback[static_cast<size_t>(i1 - 1)]) fallback_accum[static_cast<size_t>(i1 - 1)] += tn;
                        if (needs_fallback[static_cast<size_t>(i2 - 1)]) fallback_accum[static_cast<size_t>(i2 - 1)] += tn;
                        if (needs_fallback[static_cast<size_t>(i3 - 1)]) fallback_accum[static_cast<size_t>(i3 - 1)] += tn;
                    }
                }
                out.indices.push_back(base_vert + static_cast<uint32_t>(i1 - 1));
                out.indices.push_back(base_vert + static_cast<uint32_t>(i2 - 1));
                out.indices.push_back(base_vert + static_cast<uint32_t>(i3 - 1));
            }

            if (any_fallback) {
                for (int n = 0; n < nb_nodes; ++n) {
                    if (!needs_fallback[static_cast<size_t>(n)]) continue;
                    gp_Vec acc = fallback_accum[static_cast<size_t>(n)];
                    double mag = acc.Magnitude();
                    if (std::isfinite(mag) && mag > 1e-12) {
                        acc /= mag;
                        size_t off = static_cast<size_t>(base_vert + static_cast<uint32_t>(n)) * 3;
                        out.normals[off + 0] = static_cast<float>(acc.X());
                        out.normals[off + 1] = static_cast<float>(acc.Y());
                        out.normals[off + 2] = static_cast<float>(acc.Z());
                    }
                }
            }
        }

        // Extract sharp B-Rep edge polylines for crisp CAD wireframe & interactive edge picking
        TopTools_IndexedMapOfShape edge_map;
        TopExp::MapShapes(shape.shape, TopAbs_EDGE, edge_map);
        TopTools_IndexedDataMapOfShapeListOfShape edge_faces_map;
        TopExp::MapShapesAndAncestors(shape.shape, TopAbs_EDGE, TopAbs_FACE, edge_faces_map);

        // Compute deterministic FNV-1a 64-bit adjacency_hash on each FaceMeta from sorted
        // (adjacent_face_surface_type_u8, quantized_area_mm2) across all edge-adjacent faces.
        {
            const size_t num_faces = out.faces.size();
            std::vector<std::vector<uint32_t>> adj_ids(num_faces);
            for (int e_idx = 1; e_idx <= edge_faces_map.Extent(); ++e_idx) {
                const TopTools_ListOfShape& fl = edge_faces_map.FindFromIndex(e_idx);
                std::vector<uint32_t> incident;
                for (TopTools_ListOfShape::Iterator it(fl); it.More(); it.Next()) {
                    int fidx = face_map.FindIndex(it.Value());
                    if (fidx >= 1 && static_cast<size_t>(fidx) <= num_faces) {
                        uint32_t u = static_cast<uint32_t>(fidx - 1);
                        if (std::find(incident.begin(), incident.end(), u) == incident.end()) {
                            incident.push_back(u);
                        }
                    }
                }
                for (size_t i = 0; i < incident.size(); ++i) {
                    for (size_t j = i + 1; j < incident.size(); ++j) {
                        uint32_t a = incident[i];
                        uint32_t b = incident[j];
                        auto& list_a = adj_ids[a];
                        if (std::find(list_a.begin(), list_a.end(), b) == list_a.end()) {
                            list_a.push_back(b);
                        }
                        auto& list_b = adj_ids[b];
                        if (std::find(list_b.begin(), list_b.end(), a) == list_b.end()) {
                            list_b.push_back(a);
                        }
                    }
                }
            }

            for (size_t f = 0; f < num_faces; ++f) {
                std::vector<std::pair<uint8_t, int64_t>> sigs;
                sigs.reserve(adj_ids[f].size());
                for (uint32_t nb : adj_ids[f]) {
                    const FaceMeta& nfm = out.faces[nb];
                    double area_val = std::isfinite(nfm.area) ? std::abs(nfm.area) : 0.0;
                    int64_t q_area = static_cast<int64_t>(std::llround(area_val * 10.0));
                    sigs.emplace_back(nfm.surface_type, q_area);
                }
                std::sort(sigs.begin(), sigs.end());

                uint64_t h = 14695981039346656037ULL;
                auto mix_u8 = [&](uint8_t byte) {
                    h ^= static_cast<uint64_t>(byte);
                    h *= 1099511628211ULL;
                };
                uint32_t cnt = static_cast<uint32_t>(sigs.size());
                for (int b = 0; b < 4; ++b) {
                    mix_u8(static_cast<uint8_t>((cnt >> (b * 8)) & 0xFF));
                }
                for (const auto& kv : sigs) {
                    mix_u8(kv.first);
                    uint64_t qa = static_cast<uint64_t>(kv.second);
                    for (int b = 0; b < 8; ++b) {
                        mix_u8(static_cast<uint8_t>((qa >> (b * 8)) & 0xFF));
                    }
                }
                out.faces[f].adjacency_hash = h;
            }
        }
        for (int e_idx = 1; e_idx <= edge_map.Extent(); ++e_idx) {
            if (occt_is_cancelled()) {
                return TessellationResult{};
            }
            try {
                const TopoDS_Edge& edge = TopoDS::Edge(edge_map(e_idx));
                if (BRep_Tool::Degenerated(edge)) {
                    continue;
                }
                // Skip periodic cylindrical UV seam edges so cylinders look crisp like SolidWorks
                if (edge_faces_map.Contains(edge)) {
                    const TopTools_ListOfShape& fl = edge_faces_map.FindFromKey(edge);
                    if (fl.Extent() == 1 || (fl.Extent() == 2 && fl.First().IsSame(fl.Last()))) {
                        continue;
                    }
                }
                TopLoc_Location edge_loc;
                Standard_Real c_first = 0.0, c_last = 0.0;
                Handle(Geom_Curve) geom_curve = BRep_Tool::Curve(edge, edge_loc, c_first, c_last);
                if (geom_curve.IsNull()) {
                    continue;
                }
                BRepAdaptor_Curve curve(edge);
                double first = curve.FirstParameter();
                double last = curve.LastParameter();
                if (!std::isfinite(first) || !std::isfinite(last)) {
                    continue;
                }

                EdgeMeta emeta{};
                emeta.id = static_cast<uint32_t>(e_idx);
                GProp_GProps lprops;
                BRepGProp::LinearProperties(edge, lprops);
                emeta.length = lprops.Mass();
                gp_Pnt mid;
                gp_Vec tang;
                curve.D1(0.5 * (first + last), mid, tang);
                emeta.mx = static_cast<float>(mid.X());
                emeta.my = static_cast<float>(mid.Y());
                emeta.mz = static_cast<float>(mid.Z());
                emeta.mx_f64 = mid.X();
                emeta.my_f64 = mid.Y();
                emeta.mz_f64 = mid.Z();
                double tmag = tang.Magnitude();
                if (tmag > 1e-12) {
                    tang /= tmag;
                    emeta.tx = static_cast<float>(tang.X());
                    emeta.ty = static_cast<float>(tang.Y());
                    emeta.tz = static_cast<float>(tang.Z());
                }
                switch (curve.GetType()) {
                    case GeomAbs_Line: emeta.curve_type = 0; break;
                    case GeomAbs_Circle: emeta.curve_type = 1; break;
                    case GeomAbs_Ellipse: emeta.curve_type = 2; break;
                    case GeomAbs_BSplineCurve:
                    case GeomAbs_BezierCurve: emeta.curve_type = 3; break;
                    default: emeta.curve_type = 4; break;
                }
                emeta.is_circular = (curve.GetType() == GeomAbs_Circle);
                emeta.radius = emeta.is_circular ? curve.Circle().Radius() : 0.0;
                Bnd_Box ebox;
                BRepBndLib::Add(edge, ebox, false);
                if (!ebox.IsVoid()) {
                    double x0, y0, z0, x1, y1, z1;
                    ebox.Get(x0, y0, z0, x1, y1, z1);
                    emeta.bmin_x = static_cast<float>(x0);
                    emeta.bmin_y = static_cast<float>(y0);
                    emeta.bmin_z = static_cast<float>(z0);
                    emeta.bmax_x = static_cast<float>(x1);
                    emeta.bmax_y = static_cast<float>(y1);
                    emeta.bmax_z = static_cast<float>(z1);
                    emeta.bmin_x_f64 = x0;
                    emeta.bmin_y_f64 = y0;
                    emeta.bmin_z_f64 = z0;
                    emeta.bmax_x_f64 = x1;
                    emeta.bmax_y_f64 = y1;
                    emeta.bmax_z_f64 = z1;
                }
                if (edge_faces_map.Contains(edge)) {
                    const TopTools_ListOfShape& fl = edge_faces_map.FindFromKey(edge);
                    for (TopTools_ListOfShape::Iterator it(fl); it.More(); it.Next()) {
                        int fidx = face_map.FindIndex(it.Value());
                        if (fidx <= 0) continue;
                        uint32_t uid = static_cast<uint32_t>(fidx);
                        if (emeta.face_a == 0) {
                            emeta.face_a = uid;
                        } else if (emeta.face_b == 0 && uid != emeta.face_a) {
                            emeta.face_b = uid;
                            break;
                        }
                    }
                }
                out.edges.push_back(emeta);

                GCPnts_UniformDeflection disc(curve, linear_deflection * 0.5, true);
                if (disc.IsDone() && disc.NbPoints() >= 2) {
                    int np = disc.NbPoints();
                    for (int k = 1; k < np; ++k) {
                        gp_Pnt p0 = disc.Value(k);
                        gp_Pnt p1 = disc.Value(k + 1);
                        out.edge_positions.push_back(static_cast<float>(p0.X()));
                        out.edge_positions.push_back(static_cast<float>(p0.Y()));
                        out.edge_positions.push_back(static_cast<float>(p0.Z()));
                        out.edge_positions.push_back(static_cast<float>(p1.X()));
                        out.edge_positions.push_back(static_cast<float>(p1.Y()));
                        out.edge_positions.push_back(static_cast<float>(p1.Z()));
                        out.local_edge_positions.push_back(static_cast<float>(p0.X() - origin_x));
                        out.local_edge_positions.push_back(static_cast<float>(p0.Y() - origin_y));
                        out.local_edge_positions.push_back(static_cast<float>(p0.Z() - origin_z));
                        out.local_edge_positions.push_back(static_cast<float>(p1.X() - origin_x));
                        out.local_edge_positions.push_back(static_cast<float>(p1.Y() - origin_y));
                        out.local_edge_positions.push_back(static_cast<float>(p1.Z() - origin_z));
                        out.edge_segment_ids.push_back(static_cast<uint32_t>(e_idx));
                        out.edge_segment_ids.push_back(static_cast<uint32_t>(e_idx));
                    }
                }
            } catch (const Standard_Failure&) {
                continue;
            }
        }

        const uint64_t tri_hint =
            4096ULL +
            static_cast<uint64_t>(out.positions.size()) * 16ULL +
            static_cast<uint64_t>(out.indices.size()) * 8ULL;
        shape.note_retire_bytes_hint(tri_hint);
        return out;
    } catch (const Standard_Failure&) {
        return TessellationResult{};
    } catch (...) {
        return TessellationResult{};
    }
}

namespace {
bool inertia_tensor_physically_valid(const gp_Mat& mat, double sign) {
    const double ixx = sign * mat(1, 1);
    const double iyy = sign * mat(2, 2);
    const double izz = sign * mat(3, 3);
    const double ixy = sign * 0.5 * (mat(1, 2) + mat(2, 1));
    const double ixz = sign * 0.5 * (mat(1, 3) + mat(3, 1));
    const double iyz = sign * 0.5 * (mat(2, 3) + mat(3, 2));
    if (!std::isfinite(ixx) || !std::isfinite(iyy) || !std::isfinite(izz) ||
        !std::isfinite(ixy) || !std::isfinite(ixz) || !std::isfinite(iyz)) {
        return false;
    }
    const double trace = ixx + iyy + izz;
    const double eps = 1e-5 * std::max(std::abs(trace), 1.0);
    if (ixx < -eps || iyy < -eps || izz < -eps) {
        return false;
    }
    // Rigid-body principal/diagonal triangle inequalities: Ixx + Iyy >= Izz, etc.
    if (ixx + iyy + eps < izz || iyy + izz + eps < ixx || izz + ixx + eps < iyy) {
        return false;
    }
    return true;
}

double inertia_frobenius_norm(const gp_Mat& mat) {
    double s = 0.0;
    for (int r = 1; r <= 3; ++r) {
        for (int c = 1; c <= 3; ++c) {
            const double v = mat(r, c);
            s += v * v;
        }
    }
    return std::sqrt(s);
}

double inertia_diff_frobenius(const gp_Mat& a, double sign_a, const gp_Mat& b, double sign_b) {
    double s = 0.0;
    for (int r = 1; r <= 3; ++r) {
        for (int c = 1; c <= 3; ++c) {
            const double d = sign_a * a(r, c) - sign_b * b(r, c);
            s += d * d;
        }
    }
    return std::sqrt(s);
}

// Self-verifying adaptive volume, center-of-mass, and inertia integration (FIX-10):
// 1. Runs OCCT's fast adaptive 2D Gauss integrator (Eps = 1e-6) to eliminate ~1e-5
//    non-adaptive quadrature drift on obliquely trimmed curved faces (critical for
//    sub-micron ISO 21940-11 dynamic balancing).
// 2. Independently validates VOLUME, CENTER OF MASS, and INERTIA TENSOR against OCCT's
//    span-aware fixed Gauss integrator (~2 ms): any discrepancy in volume (> 0.1%), CG
//    (> 1% of characteristic length), inertia Frobenius norm (> 0.5%), or rigid-body
//    triangle-inequality violation triggers VolumePropertiesGK(IsUseSpan = True) with
//    explicit CG/inertia control and independent validation before acceptance.
void compute_volume_props_accurate(
    const TopoDS_Shape& shape,
    GProp_GProps& vprops,
    const gp_Pnt& ref_pt,
    bool need_cg,
    bool need_inertia) {
    GProp_GProps base_props(ref_pt);
    BRepGProp::VolumeProperties(shape, base_props);
    const double v_base = base_props.Mass();
    const double sign_base = (v_base < 0.0) ? -1.0 : 1.0;

    GProp_GProps adapt_props(ref_pt);
    bool adapt_ok = false;
    try {
        BRepGProp::VolumeProperties(shape, adapt_props, 1e-6);
        const double v_adapt = adapt_props.Mass();
        const double sign_adapt = (v_adapt < 0.0) ? -1.0 : 1.0;

        adapt_ok = std::isfinite(v_adapt) && std::isfinite(v_base) &&
            (v_base * v_adapt >= 0.0) &&
            (std::abs(v_adapt - v_base) <= 1e-3 * std::max(std::abs(v_base), 1.0));

        if (adapt_ok && need_cg && std::abs(v_base) > 1e-12) {
            gp_Pnt cg_base = base_props.CentreOfMass();
            gp_Pnt cg_adapt = adapt_props.CentreOfMass();
            const bool cg_finite =
                std::isfinite(cg_base.X()) && std::isfinite(cg_base.Y()) && std::isfinite(cg_base.Z()) &&
                std::isfinite(cg_adapt.X()) && std::isfinite(cg_adapt.Y()) && std::isfinite(cg_adapt.Z());
            const double l_char = std::max(std::cbrt(std::abs(v_base)), 1.0);
            if (!cg_finite || cg_adapt.Distance(cg_base) > 1e-2 * l_char) {
                adapt_ok = false;
            }
        }

        if (adapt_ok && need_inertia && std::abs(v_base) > 1e-12) {
            const gp_Mat m_base = base_props.MatrixOfInertia();
            const gp_Mat m_adapt = adapt_props.MatrixOfInertia();
            if (!inertia_tensor_physically_valid(m_adapt, sign_adapt)) {
                adapt_ok = false;
            } else if (inertia_tensor_physically_valid(m_base, sign_base)) {
                const double norm_base = std::max(inertia_frobenius_norm(m_base), 1.0);
                const double diff_frob = inertia_diff_frobenius(m_adapt, sign_adapt, m_base, sign_base);
                if (!std::isfinite(diff_frob) || diff_frob > 5e-3 * norm_base) {
                    adapt_ok = false;
                }
            }
        }
    } catch (const Standard_Failure&) {
        adapt_ok = false;
    }

    if (adapt_ok) {
        vprops = adapt_props;
        return;
    }

    try {
        GProp_GProps gk_props(ref_pt);
        const Standard_Real err = BRepGProp::VolumePropertiesGK(
            shape,
            gk_props,
            1e-5,
            Standard_False,
            Standard_True,
            need_cg ? Standard_True : Standard_False,
            need_inertia ? Standard_True : Standard_False,
            Standard_False);
        const double v_gk = gk_props.Mass();
        if (err >= 0.0 && err <= 1e-2 && std::isfinite(v_gk) && (v_base * v_gk >= 0.0)) {
            bool gk_ok = true;
            if (need_cg && std::abs(v_gk) > 1e-12) {
                gp_Pnt cg_gk = gk_props.CentreOfMass();
                gk_ok = std::isfinite(cg_gk.X()) && std::isfinite(cg_gk.Y()) && std::isfinite(cg_gk.Z());
            }
            if (gk_ok && need_inertia && std::abs(v_gk) > 1e-12) {
                const double sign_gk = (v_gk < 0.0) ? -1.0 : 1.0;
                gk_ok = inertia_tensor_physically_valid(gk_props.MatrixOfInertia(), sign_gk);
            }
            if (gk_ok) {
                vprops = gk_props;
                return;
            }
        }
    } catch (const Standard_Failure&) {
    }
    vprops = base_props;
}
} // namespace

MassPropsResult compute_mass_props(const ShapeHandle& shape) {
    try {
        OcctScopedLock lock(g_occt_kernel_mutex);
        MassPropsResult out{};
        if (shape.shape.IsNull()) {
            return out;
        }
        Bnd_Box bbox;
        // Use exact tight B-Rep extrema (AddOptimal, ignoring stale triangulation & control-polygon hulls)
        // so mass_properties bounding boxes are accurate to sub-micron precision before & after STEP round-trips.
        BRepBndLib::AddOptimal(shape.shape, bbox, Standard_False, Standard_False);
        if (bbox.IsVoid()) {
            BRepBndLib::Add(shape.shape, bbox);
        }
        gp_Pnt ref_pt(0.0, 0.0, 0.0);
        if (!bbox.IsVoid()) {
            double bx0 = 0.0, by0 = 0.0, bz0 = 0.0, bx1 = 0.0, by1 = 0.0, bz1 = 0.0;
            bbox.Get(bx0, by0, bz0, bx1, by1, bz1);
            const double cx = 0.5 * (bx0 + bx1);
            const double cy = 0.5 * (by0 + by1);
            const double cz = 0.5 * (bz0 + bz1);
            if (std::isfinite(cx) && std::isfinite(cy) && std::isfinite(cz)) {
                ref_pt = gp_Pnt(cx, cy, cz);
            }
        }
        GProp_GProps vprops;
        compute_volume_props_accurate(shape.shape, vprops, ref_pt, true, false);
        out.volume_mm3 = std::isfinite(vprops.Mass()) ? std::abs(vprops.Mass()) : 0.0;
        gp_Pnt com = vprops.CentreOfMass();
        out.com_x = std::isfinite(com.X()) ? com.X() : 0.0;
        out.com_y = std::isfinite(com.Y()) ? com.Y() : 0.0;
        out.com_z = std::isfinite(com.Z()) ? com.Z() : 0.0;

        GProp_GProps sprops;
        BRepGProp::SurfaceProperties(shape.shape, sprops);
        out.surface_area_mm2 = std::isfinite(sprops.Mass()) ? std::abs(sprops.Mass()) : 0.0;

        if (!bbox.IsVoid()) {
            bbox.Get(
                out.bbox_min_x, out.bbox_min_y, out.bbox_min_z,
                out.bbox_max_x, out.bbox_max_y, out.bbox_max_z);
        }

        TopTools_IndexedMapOfShape faces, edges, solids;
        TopExp::MapShapes(shape.shape, TopAbs_FACE, faces);
        TopExp::MapShapes(shape.shape, TopAbs_EDGE, edges);
        TopExp::MapShapes(shape.shape, TopAbs_SOLID, solids);
        out.num_faces = static_cast<uint32_t>(faces.Extent());
        out.num_edges = static_cast<uint32_t>(edges.Extent());
        out.num_solids = static_cast<uint32_t>(solids.Extent());

        return out;
    } catch (const Standard_Failure&) {
        return MassPropsResult{};
    } catch (...) {
        return MassPropsResult{};
    }
}

InertiaPropsResult compute_inertia_props(const ShapeHandle& shape) {
    try {
        OcctScopedLock lock(g_occt_kernel_mutex);
        InertiaPropsResult out{};
        out.valid = false;
        if (shape.shape.IsNull()) {
            return out;
        }

        // Anchor the GProp integration frame near the shape's tight bounding-box center
        // so distant translations do not suffer parallel-axis cancellation.
        Bnd_Box bbox;
        BRepBndLib::AddOptimal(shape.shape, bbox, Standard_False, Standard_False);
        if (bbox.IsVoid()) {
            BRepBndLib::Add(shape.shape, bbox);
        }
        gp_Pnt ref_pt(0.0, 0.0, 0.0);
        if (!bbox.IsVoid()) {
            double xmin = 0.0, ymin = 0.0, zmin = 0.0;
            double xmax = 0.0, ymax = 0.0, zmax = 0.0;
            bbox.Get(xmin, ymin, zmin, xmax, ymax, zmax);
            if (std::isfinite(xmin) && std::isfinite(xmax) &&
                std::isfinite(ymin) && std::isfinite(ymax) &&
                std::isfinite(zmin) && std::isfinite(zmax)) {
                ref_pt.SetCoord(
                    0.5 * (xmin + xmax),
                    0.5 * (ymin + ymax),
                    0.5 * (zmin + zmax));
            }
        }

        GProp_GProps vprops(ref_pt);
        compute_volume_props_accurate(shape.shape, vprops, ref_pt, true, true);
        const double raw_vol = vprops.Mass();
        if (!std::isfinite(raw_vol) || std::abs(raw_vol) <= 1e-12) {
            return out;
        }
        const double sign = (raw_vol < 0.0) ? -1.0 : 1.0;

        gp_Mat mat = vprops.MatrixOfInertia();
        const double ixx = sign * mat(1, 1);
        const double iyy = sign * mat(2, 2);
        const double izz = sign * mat(3, 3);
        // Symmetrize off-diagonal entries for numerical cleanliness.
        // OCCT MatrixOfInertia() returns the central inertia tensor directly (off-diagonals = -integral(x_i x_j dV)).
        const double ixy = sign * 0.5 * (mat(1, 2) + mat(2, 1));
        const double ixz = sign * 0.5 * (mat(1, 3) + mat(3, 1));
        const double iyz = sign * 0.5 * (mat(2, 3) + mat(3, 2));

        if (!std::isfinite(ixx) || !std::isfinite(iyy) || !std::isfinite(izz) ||
            !std::isfinite(ixy) || !std::isfinite(ixz) || !std::isfinite(iyz)) {
            return out;
        }

        out.ixx_mm5 = std::max(ixx, 0.0);
        out.iyy_mm5 = std::max(iyy, 0.0);
        out.izz_mm5 = std::max(izz, 0.0);
        out.ixy_mm5 = ixy;
        out.ixz_mm5 = ixz;
        out.iyz_mm5 = iyz;

        GProp_PrincipalProps pr = vprops.PrincipalProperties();
        double pm0 = 0.0, pm1 = 0.0, pm2 = 0.0;
        pr.Moments(pm0, pm1, pm2);
        if (!std::isfinite(pm0) || !std::isfinite(pm1) || !std::isfinite(pm2)) {
            return out;
        }
        pm0 = std::max(sign * pm0, 0.0);
        pm1 = std::max(sign * pm1, 0.0);
        pm2 = std::max(sign * pm2, 0.0);

        struct AxisPair {
            double moment;
            double dir[3];
            bool has_dir;
        };
        AxisPair pairs[3] = {
            {pm0, {1.0, 0.0, 0.0}, false},
            {pm1, {0.0, 1.0, 0.0}, false},
            {pm2, {0.0, 0.0, 1.0}, false},
        };

        auto try_get_axis = [&](int idx) {
            try {
                gp_Vec v;
                if (idx == 0) {
                    v = pr.FirstAxisOfInertia();
                } else if (idx == 1) {
                    v = pr.SecondAxisOfInertia();
                } else {
                    v = pr.ThirdAxisOfInertia();
                }
                const double mag = v.Magnitude();
                if (std::isfinite(mag) && mag > 1e-12 &&
                    std::isfinite(v.X()) && std::isfinite(v.Y()) && std::isfinite(v.Z())) {
                    pairs[idx].dir[0] = v.X() / mag;
                    pairs[idx].dir[1] = v.Y() / mag;
                    pairs[idx].dir[2] = v.Z() / mag;
                    pairs[idx].has_dir = true;
                }
            } catch (const Standard_Failure&) {
                pairs[idx].has_dir = false;
            } catch (...) {
                pairs[idx].has_dir = false;
            }
        };
        try_get_axis(0);
        try_get_axis(1);
        try_get_axis(2);

        // Sort principal moments ascending: i1 <= i2 <= i3
        std::sort(
            std::begin(pairs),
            std::end(pairs),
            [](const AxisPair& a, const AxisPair& b) { return a.moment < b.moment; });

        auto dot3 = [](const double a[3], const double b[3]) {
            return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        };
        auto cross3 = [](const double a[3], const double b[3], double r[3]) {
            r[0] = a[1] * b[2] - a[2] * b[1];
            r[1] = a[2] * b[0] - a[0] * b[2];
            r[2] = a[0] * b[1] - a[1] * b[0];
        };
        auto normalize3 = [](double v[3]) -> bool {
            const double len = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
            if (!std::isfinite(len) || len <= 1e-12) {
                return false;
            }
            v[0] /= len;
            v[1] /= len;
            v[2] /= len;
            return true;
        };
        auto pick_perp = [&](const double a[3], double r[3]) {
            double ref[3] = {1.0, 0.0, 0.0};
            if (std::abs(a[0]) > 0.9) {
                ref[0] = 0.0;
                ref[1] = 1.0;
                ref[2] = 0.0;
            }
            cross3(a, ref, r);
            normalize3(r);
        };

        int valid_indices[3];
        int valid_count = 0;
        for (int i = 0; i < 3; ++i) {
            if (pairs[i].has_dir) {
                valid_indices[valid_count++] = i;
            }
        }

        if (valid_count == 0) {
            // Point symmetry (e.g., sphere or cube): standard Cartesian basis is principal.
            pairs[0].dir[0] = 1.0; pairs[0].dir[1] = 0.0; pairs[0].dir[2] = 0.0;
            pairs[1].dir[0] = 0.0; pairs[1].dir[1] = 1.0; pairs[1].dir[2] = 0.0;
            pairs[2].dir[0] = 0.0; pairs[2].dir[1] = 0.0; pairs[2].dir[2] = 1.0;
        } else if (valid_count == 1) {
            // Axial symmetry (e.g., cylinder/cone): preserve the unique symmetry axis at its
            // sorted index and span the orthogonal degenerate plane cleanly.
            const int k = valid_indices[0];
            const int a = (k == 0) ? 1 : 0;
            const int b = (k == 2) ? 1 : 2;
            pick_perp(pairs[k].dir, pairs[a].dir);
            cross3(pairs[k].dir, pairs[a].dir, pairs[b].dir);
            normalize3(pairs[b].dir);
        } else if (valid_count == 2) {
            const int i0 = valid_indices[0];
            const int i1 = valid_indices[1];
            const int missing = 3 - i0 - i1;
            const double d = dot3(pairs[i0].dir, pairs[i1].dir);
            for (int c = 0; c < 3; ++c) {
                pairs[i1].dir[c] -= d * pairs[i0].dir[c];
            }
            if (!normalize3(pairs[i1].dir)) {
                pick_perp(pairs[i0].dir, pairs[i1].dir);
            }
            cross3(pairs[i0].dir, pairs[i1].dir, pairs[missing].dir);
            normalize3(pairs[missing].dir);
        } else {
            // All 3 axes returned: Gram-Schmidt clean-up to guarantee exact orthonormality.
            const double d01 = dot3(pairs[0].dir, pairs[1].dir);
            for (int c = 0; c < 3; ++c) {
                pairs[1].dir[c] -= d01 * pairs[0].dir[c];
            }
            if (!normalize3(pairs[1].dir)) {
                pick_perp(pairs[0].dir, pairs[1].dir);
            }
            cross3(pairs[0].dir, pairs[1].dir, pairs[2].dir);
            normalize3(pairs[2].dir);
        }

        // Enforce a right-handed orthonormal frame: det([p1, p2, p3]) > 0.
        double c01[3];
        cross3(pairs[0].dir, pairs[1].dir, c01);
        if (dot3(c01, pairs[2].dir) < 0.0) {
            pairs[2].dir[0] = -pairs[2].dir[0];
            pairs[2].dir[1] = -pairs[2].dir[1];
            pairs[2].dir[2] = -pairs[2].dir[2];
        }

        out.i1_mm5 = pairs[0].moment;
        out.i2_mm5 = pairs[1].moment;
        out.i3_mm5 = pairs[2].moment;
        out.p1_x = pairs[0].dir[0];
        out.p1_y = pairs[0].dir[1];
        out.p1_z = pairs[0].dir[2];
        out.p2_x = pairs[1].dir[0];
        out.p2_y = pairs[1].dir[1];
        out.p2_z = pairs[1].dir[2];
        out.p3_x = pairs[2].dir[0];
        out.p3_y = pairs[2].dir[1];
        out.p3_z = pairs[2].dir[2];
        out.valid = true;
        return out;
    } catch (const Standard_Failure&) {
        return InertiaPropsResult{};
    } catch (...) {
        return InertiaPropsResult{};
    }
}

// OCCT STEPControl / IGESControl share non-thread-safe global XSControl / Interface_Static state.
// Guard all STEP/IGES data-exchange calls to prevent SIGBUS/SIGSEGV under concurrent threads.
// Strict lock order: `g_occt_kernel_mutex -> g_occt_exchange_mutex` (immortal runtime reference).
static std::mutex& g_occt_exchange_mutex = global_occt_runtime().exchange_mutex;
static std::once_flag g_occt_msg_once;

static void silence_occt_stdout() {
    std::call_once(g_occt_msg_once, []() {
        Message::DefaultMessenger()->RemovePrinters(STANDARD_TYPE(Message_Printer));
    });
}

static void append_flattened(
    BRep_Builder& builder,
    TopoDS_Compound& dst,
    const TopoDS_Shape& src) {
    if (src.IsNull()) {
        return;
    }
    if (src.ShapeType() == TopAbs_COMPOUND) {
        for (TopoDS_Iterator it(src); it.More(); it.Next()) {
            append_flattened(builder, dst, it.Value());
        }
    } else {
        builder.Add(dst, src);
    }
}

static TopoDS_Shape flatten_shape(const TopoDS_Shape& src) {
    if (src.IsNull() || src.ShapeType() != TopAbs_COMPOUND) {
        return src;
    }
    BRep_Builder builder;
    TopoDS_Compound flat;
    builder.MakeCompound(flat);
    int count = 0;
    TopoDS_Shape single;
    std::function<void(const TopoDS_Shape&)> collect = [&](const TopoDS_Shape& s) {
        if (s.IsNull()) {
            return;
        }
        if (s.ShapeType() == TopAbs_COMPOUND) {
            for (TopoDS_Iterator it(s); it.More(); it.Next()) {
                collect(it.Value());
            }
        } else {
            builder.Add(flat, s);
            if (count == 0) {
                single = s;
            }
            ++count;
        }
    };
    collect(src);
    if (count == 0) {
        return src;
    }
    if (count == 1) {
        return single;
    }
    return flat;
}

static std::string sanitize_step_name(const std::string& raw, const std::string& fallback) {
    std::string out;
    out.reserve(raw.size() + 8);
    bool prev_sep = true;
    for (size_t i = 0; i < raw.size(); ++i) {
        unsigned char c = static_cast<unsigned char>(raw[i]);
        // Transliterate UTF-8 German umlauts / Eszett to strict ASCII so STEP AP214
        // entity names remain clean ASCII while preserving readability.
        if (c == 0xC3 && i + 1 < raw.size()) {
            unsigned char next = static_cast<unsigned char>(raw[i + 1]);
            const char* repl = nullptr;
            switch (next) {
                case 0xA4: repl = "ae"; break; // ä
                case 0xB6: repl = "oe"; break; // ö
                case 0xBC: repl = "ue"; break; // ü
                case 0x84: repl = "Ae"; break; // Ä
                case 0x96: repl = "Oe"; break; // Ö
                case 0x9C: repl = "Ue"; break; // Ü
                case 0x9F: repl = "ss"; break; // ß
                default: break;
            }
            if (repl != nullptr) {
                if (out.size() + 2 <= 80) {
                    out.append(repl);
                    prev_sep = false;
                }
                ++i;
                if (out.size() >= 80) {
                    break;
                }
                continue;
            }
        }
        bool keep = (c >= 'A' && c <= 'Z') ||
                    (c >= 'a' && c <= 'z') ||
                    (c >= '0' && c <= '9') ||
                    c == '_' || c == '-' || c == '.';
        if (keep) {
            out.push_back(static_cast<char>(c));
            prev_sep = (c == '_');
        } else if (c == ' ' || c == '/' || c == '\\' || c == ':' || c == '(' || c == ')') {
            if (!prev_sep) {
                out.push_back('_');
                prev_sep = true;
            }
        } else if (c >= 0x80) {
            // Skip remaining non-ASCII UTF-8 bytes so STEP product names remain strict ASCII.
        } else {
            if (!prev_sep) {
                out.push_back('_');
                prev_sep = true;
            }
        }
        if (out.size() >= 80) {
            break;
        }
    }
    while (!out.empty() && (out.back() == '_' || out.back() == '.' || out.back() == '-')) {
        out.pop_back();
    }
    while (!out.empty() && (out.front() == '_' || out.front() == '.' || out.front() == '-')) {
        out.erase(out.begin());
    }
    return out.empty() ? fallback : out;
}

static std::string stem_from_path(const std::string& path, const std::string& fallback = "Hainbuch_Part") {
    size_t slash = path.find_last_of("/\\");
    std::string base = (slash == std::string::npos) ? path : path.substr(slash + 1);
    size_t dot = base.find_last_of('.');
    if (dot != std::string::npos && dot > 0) {
        base = base.substr(0, dot);
    }
    return sanitize_step_name(base, fallback);
}

static void export_step_file_with_schema(
    const ShapeHandle& shape,
    rust::Str path,
    const char* schema_name) {
    std::string p = to_std_string(path);
    std::string prod_name = stem_from_path(p, "Hainbuch_Part");
    OcctScopedLock kernel_lock(g_occt_kernel_mutex, "ExportSTEP");
    if (shape.shape.IsNull()) {
        throw std::runtime_error("E_NULL_SHAPE|Cannot export empty shape to STEP");
    }
    try {
        std::lock_guard<std::mutex> lock(g_occt_exchange_mutex);
        silence_occt_stdout();
        STEPControl_Controller::Init();

        struct SchemaRestorer {
            ~SchemaRestorer() {
                try {
                    Interface_Static::SetCVal("write.step.schema", "AP214IS");
                } catch (...) {
                }
            }
        } schema_guard;

        Interface_Static::SetCVal("write.step.schema", schema_name);
        Interface_Static::SetCVal("write.step.unit", "MM");
        Interface_Static::SetCVal("write.step.product.name", prod_name.c_str());

        TopoDS_Shape flat = flatten_shape(shape.shape);

        Handle(XCAFApp_Application) app = XCAFApp_Application::GetApplication();
        if (app.IsNull()) {
            throw std::runtime_error("E_IO|OCCT XCAFApp_Application::GetApplication returned null");
        }
        Handle(TDocStd_Document) doc;
        app->NewDocument("MDTV-XCAF", doc);
        if (doc.IsNull()) {
            throw std::runtime_error("E_IO|OCCT XCAF NewDocument failed");
        }
        // Explicitly declare millimeter length units on the XCAF document so XCAF PMI and
        // geometry share a consistent millimeter unit basis.
        XCAFDoc_DocumentTool::SetLengthUnit(doc, 1.0, UnitsMethods_LengthUnit_Millimeter);
        struct DocCloser {
            Handle(XCAFApp_Application) app;
            Handle(TDocStd_Document) doc;
            ~DocCloser() {
                try {
                    OcctScopedLock lock(g_occt_kernel_mutex);
                    if (!app.IsNull() && !doc.IsNull()) {
                        app->Close(doc);
                    }
                    doc.Nullify();
                    app.Nullify();
                } catch (...) {
                }
            }
        } doc_guard{app, doc};

        Handle(XCAFDoc_ShapeTool) shape_tool = XCAFDoc_DocumentTool::ShapeTool(doc->Main());
        if (shape_tool.IsNull()) {
            throw std::runtime_error("E_IO|OCCT XCAF ShapeTool is null");
        }
        // makeAssembly = Standard_False keeps single or multi-body flat compounds as a single
        // clean named part (zero anonymous nested sub-assemblies).
        TDF_Label part_label = shape_tool->AddShape(flat, Standard_False);
        if (part_label.IsNull()) {
            throw std::runtime_error("E_IO|OCCT XCAF AddShape returned null label");
        }
        TDataStd_Name::Set(part_label, TCollection_ExtendedString(prod_name.c_str(), Standard_True));
        shape_tool->UpdateAssemblies();

        STEPCAFControl_Writer writer;
        writer.SetColorMode(Standard_False);
        writer.SetNameMode(Standard_True);
        writer.SetLayerMode(Standard_False);
        if (!writer.Transfer(doc, STEPControl_AsIs)) {
            throw std::runtime_error("E_IO|OCCT STEP transfer failed");
        }
        if (writer.Write(p.c_str()) != IFSelect_RetDone) {
            throw std::runtime_error("E_IO|OCCT STEP write failed: " + p);
        }
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(std::string("E_IO|OCCT STEP export error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_IO|Unknown C++ exception in export_step_file_with_schema");
    }
}

void export_step_file(const ShapeHandle& shape, rust::Str path) {
    export_step_file_with_schema(shape, path, "AP214IS");
}

void export_step_ap242_file(const ShapeHandle& shape, rust::Str path) {
    export_step_file_with_schema(shape, path, "AP242DIS");
}

static XCAFDimTolObjects_GeomToleranceType map_pmi_gdt_type(uint32_t code) {
    switch (code) {
        case 0: return XCAFDimTolObjects_GeomToleranceType_Flatness;
        case 1: return XCAFDimTolObjects_GeomToleranceType_Straightness;
        case 2: return XCAFDimTolObjects_GeomToleranceType_CircularityOrRoundness;
        case 3: return XCAFDimTolObjects_GeomToleranceType_Cylindricity;
        case 4: return XCAFDimTolObjects_GeomToleranceType_ProfileOfLine;
        case 5: return XCAFDimTolObjects_GeomToleranceType_ProfileOfSurface;
        case 6: return XCAFDimTolObjects_GeomToleranceType_Parallelism;
        case 7: return XCAFDimTolObjects_GeomToleranceType_Perpendicularity;
        case 8: return XCAFDimTolObjects_GeomToleranceType_Angularity;
        case 9: return XCAFDimTolObjects_GeomToleranceType_Position;
        case 10: return XCAFDimTolObjects_GeomToleranceType_Concentricity;
        case 11: return XCAFDimTolObjects_GeomToleranceType_CircularRunout;
        case 12: return XCAFDimTolObjects_GeomToleranceType_TotalRunout;
        default:
            throw std::runtime_error(
                "E_INVALID_INPUT|PMI gdt_type code out of range (expected 0..=12)");
    }
}

static XCAFDimTolObjects_DimensionType map_pmi_dim_kind(uint32_t code) {
    switch (code) {
        case 0: return XCAFDimTolObjects_DimensionType_Size_Diameter;
        case 1: return XCAFDimTolObjects_DimensionType_Size_Radius;
        case 2: return XCAFDimTolObjects_DimensionType_Size_Thickness;
        case 3: return XCAFDimTolObjects_DimensionType_Location_LinearDistance;
        case 4: return XCAFDimTolObjects_DimensionType_Size_Angular;
        case 5: return XCAFDimTolObjects_DimensionType_Location_Angular;
        default:
            throw std::runtime_error(
                "E_INVALID_INPUT|PMI dim_kind code out of range (expected 0..=5)");
    }
}

struct PmiDatumInputCpp {
    std::string letter;
    uint32_t face_id = 0;
};

struct PmiGdtInputCpp {
    uint32_t gdt_type = 0;
    double tolerance_mm = 0.0;
    uint32_t face_id = 0;
    std::vector<uint32_t> extra_face_ids;
    std::string datum_letter;
    std::string note;
    // Bitmask of OCCT 7.9.3 round-trip-verified native XCAF GDT modifiers:
    //   bit 0 (0x01): MAXIMUM_MATERIAL_REQUIREMENT (M)
    //   bit 1 (0x02): LEAST_MATERIAL_REQUIREMENT   (L)
    //   bit 2 (0x04): STATISTICAL_TOLERANCE        <ST>
    //   bit 3 (0x08): FREE_STATE                   (F)
    //   bit 4 (0x10): TANGENT_PLANE                (T)
    uint32_t modifier_bits = 0;
};

struct PmiDimInputCpp {
    uint32_t dim_kind = 0;
    std::string name;
    std::vector<uint32_t> first_face_ids;
    std::vector<uint32_t> second_face_ids;
    bool has_nominal = false;
    double nominal_si = 0.0;
    bool has_plus_minus = false;
    double lower_tol_si = 0.0;
    double upper_tol_si = 0.0;
    bool has_range = false;
    double lower_limit_si = 0.0;
    double upper_limit_si = 0.0;
};

static void export_step_ap242_semantic_pmi_impl(
    const ShapeHandle& shape,
    const std::string& p,
    const std::string& raw_part_name,
    const std::vector<PmiGdtInputCpp>& gdts,
    const std::vector<PmiDatumInputCpp>& datums,
    const std::vector<PmiDimInputCpp>& dims) {
    std::string clean_part_name = sanitize_step_name(
        raw_part_name,
        stem_from_path(p, "Hainbuch_Part"));
    OcctScopedLock kernel_lock(g_occt_kernel_mutex, "ExportSTEPPMI");
    if (shape.shape.IsNull()) {
        throw std::runtime_error("E_NULL_SHAPE|Cannot export null shape to STEP AP242 PMI");
    }
    try {
        std::lock_guard<std::mutex> lock(g_occt_exchange_mutex);
        silence_occt_stdout();
        STEPControl_Controller::Init();

        struct SchemaRestorer {
            ~SchemaRestorer() {
                try {
                    Interface_Static::SetCVal("write.step.schema", "AP214IS");
                } catch (...) {
                }
            }
        } schema_guard;

        Interface_Static::SetCVal("write.step.schema", "AP242DIS");
        Interface_Static::SetCVal("write.step.unit", "MM");
        Interface_Static::SetCVal("write.step.product.name", clean_part_name.c_str());

        Handle(XCAFApp_Application) app = XCAFApp_Application::GetApplication();
        if (app.IsNull()) {
            throw std::runtime_error("E_IO|OCCT XCAFApp_Application returned null");
        }
        Handle(TDocStd_Document) doc;
        app->NewDocument("MDTV-XCAF", doc);
        if (doc.IsNull()) {
            throw std::runtime_error("E_IO|OCCT XCAF NewDocument failed");
        }
        // Explicitly declare millimeter length units on the XCAF document so XCAF PMI and
        // geometry share a consistent millimeter unit basis.
        XCAFDoc_DocumentTool::SetLengthUnit(doc, 1.0, UnitsMethods_LengthUnit_Millimeter);

        struct DocCloser {
            Handle(XCAFApp_Application) app;
            Handle(TDocStd_Document) doc;
            ~DocCloser() {
                try {
                    OcctScopedLock lock(g_occt_kernel_mutex);
                    if (!app.IsNull() && !doc.IsNull()) {
                        app->Close(doc);
                    }
                    doc.Nullify();
                    app.Nullify();
                } catch (...) {
                }
            }
        } doc_guard{app, doc};

        Handle(XCAFDoc_ShapeTool) shape_tool = XCAFDoc_DocumentTool::ShapeTool(doc->Main());
        Handle(XCAFDoc_DimTolTool) dimtol_tool = XCAFDoc_DocumentTool::DimTolTool(doc->Main());
        if (shape_tool.IsNull() || dimtol_tool.IsNull()) {
            throw std::runtime_error("E_IO|OCCT XCAF ShapeTool or DimTolTool is null");
        }

        TopoDS_Shape flat = flatten_shape(shape.shape);
        BRepBuilderAPI_Copy unique_copy(flat, Standard_True);
        TopoDS_Shape unique_shape = (unique_copy.IsDone() && !unique_copy.Shape().IsNull())
            ? unique_copy.Shape()
            : flat;

        TDF_Label part_label = shape_tool->AddShape(unique_shape, Standard_False);
        if (part_label.IsNull()) {
            throw std::runtime_error("E_IO|OCCT XCAF AddShape returned null part label");
        }
        TDataStd_Name::Set(part_label, TCollection_ExtendedString(clean_part_name.c_str(), Standard_True));

        TopTools_IndexedMapOfShape face_map;
        TopExp::MapShapes(unique_shape, TopAbs_FACE, face_map);
        const int num_faces = face_map.Extent();

        auto trim_ascii = [](std::string s) -> std::string {
            while (!s.empty() && (s.front() == ' ' || s.front() == '\t' || s.front() == '\r' || s.front() == '\n')) {
                s.erase(s.begin());
            }
            while (!s.empty() && (s.back() == ' ' || s.back() == '\t' || s.back() == '\r' || s.back() == '\n')) {
                s.pop_back();
            }
            return s;
        };

        auto get_face_label = [&](uint32_t face_id) -> TDF_Label {
            if (num_faces <= 0) {
                throw std::runtime_error(
                    "E_INVALID_INPUT|PMI face_id out of range (shape has no faces)");
            }
            if (face_id == 0) {
                throw std::runtime_error(
                    "E_INVALID_INPUT|PMI face_id must be >= 1 (explicit B-Rep face binding required; 0 is forbidden)");
            }
            if (face_id > static_cast<uint32_t>(num_faces)) {
                throw std::runtime_error(
                    "E_INVALID_INPUT|PMI face_id " + std::to_string(face_id) +
                    " exceeds shape face count " + std::to_string(num_faces));
            }
            int idx = static_cast<int>(face_id);
            const TopoDS_Shape& f = face_map(idx);
            TDF_Label sub = shape_tool->AddSubShape(part_label, f);
            return sub.IsNull() ? part_label : sub;
        };

        // 1. Validate & map semantic XCAF Datums (A, B, C...) to target B-Rep face labels.
        // Multiple PmiDatumInputCpp entries sharing the same letter accumulate into a single
        // multi-face DATUM_FEATURE (`COMPOSITE_SHAPE_ASPECT`) preserving full multi-pad /
        // split-cylinder scope. OCCT STEPCAFControl_Writer only emits DATUM_REFERENCE_COMPARTMENT
        // / DATUM_SYSTEM entries when XCAFDimTolObjects_DatumObject::SetPosition(1..N) is
        // populated (1=primary, 2=secondary, 3=tertiary). We therefore allocate cached
        // per-(letter, position) datum labels so arbitrary DRF orders (e.g. A|B|C and B|A in the
        // same part) export cleanly without dropping orientation tolerances such as
        // PERPENDICULARITY_TOLERANCE.
        std::map<std::string, std::vector<TDF_Label>> datum_face_labels;
        std::map<std::string, std::set<uint32_t>> datum_seen_face_ids;
        std::vector<std::string> datum_letter_order;
        for (const auto& d : datums) {
            std::string letter = trim_ascii(d.letter);
            if (letter.empty()) {
                throw std::runtime_error("E_INVALID_INPUT|PMI datum letter cannot be empty");
            }
            TDF_Label flab = get_face_label(d.face_id);
            if (datum_face_labels.find(letter) == datum_face_labels.end()) {
                datum_letter_order.push_back(letter);
            }
            if (datum_seen_face_ids[letter].insert(d.face_id).second) {
                datum_face_labels[letter].push_back(flab);
            }
        }

        std::map<std::pair<std::string, int>, TDF_Label> datum_slot_labels;
        std::set<std::string> registered_datum_letters;
        auto get_or_create_datum_slot = [&](const std::string& letter, int pos) -> TDF_Label {
            const auto key = std::make_pair(letter, pos);
            auto it = datum_slot_labels.find(key);
            if (it != datum_slot_labels.end()) {
                return it->second;
            }
            auto fit = datum_face_labels.find(letter);
            if (fit == datum_face_labels.end() || fit->second.empty()) {
                throw std::runtime_error(
                    "E_INVALID_INPUT|PMI GD&T references unregistered datum '" + letter + "'");
            }
            TDF_Label dat_lab = dimtol_tool->AddDatum();
            if (dat_lab.IsNull()) {
                throw std::runtime_error("E_IO|OCCT XCAF AddDatum returned null label");
            }
            Handle(XCAFDimTolObjects_DatumObject) dobj = new XCAFDimTolObjects_DatumObject();
            dobj->SetName(new TCollection_HAsciiString(letter.c_str()));
            dobj->SetSemanticName(new TCollection_HAsciiString(("Datum_" + letter).c_str()));
            dobj->SetPosition(pos);
            Handle(XCAFDoc_Datum) dat_attr = XCAFDoc_Datum::Set(dat_lab);
            if (!dat_attr.IsNull()) {
                dat_attr->SetObject(dobj);
            }
            TDF_LabelSequence seq;
            for (const TDF_Label& flab : fit->second) {
                seq.Append(flab);
            }
            dimtol_tool->SetDatum(seq, dat_lab);
            datum_slot_labels[key] = dat_lab;
            registered_datum_letters.insert(letter);
            return dat_lab;
        };

        // 2. Register semantic ISO-GPS Geometric Tolerances (GD&T) linked to faces and Datums,
        //    including OCCT 7.9.3 round-trip-verified native modifiers (M), (L), <ST>, (F), (T).
        for (const auto& g : gdts) {
            if (!std::isfinite(g.tolerance_mm) || g.tolerance_mm <= 0.0) {
                throw std::runtime_error(
                    "E_INVALID_INPUT|PMI geometric tolerance_mm must be finite and > 0");
            }
            if ((g.modifier_bits & ~0x1Fu) != 0u) {
                throw std::runtime_error(
                    "E_INVALID_INPUT|PMI geometric tolerance contains unsupported modifier bit(s)");
            }
            if ((g.modifier_bits & 0x01u) != 0u && (g.modifier_bits & 0x02u) != 0u) {
                throw std::runtime_error(
                    "E_INVALID_INPUT|PMI geometric tolerance cannot set both MMC (M) and LMC (L)");
            }
            TDF_LabelSequence gdt_face_seq;
            std::set<uint32_t> gdt_seen_fids;
            std::vector<uint32_t> all_gdt_fids;
            all_gdt_fids.reserve(1 + g.extra_face_ids.size());
            all_gdt_fids.push_back(g.face_id);
            for (uint32_t efid : g.extra_face_ids) {
                all_gdt_fids.push_back(efid);
            }
            for (uint32_t cur_fid : all_gdt_fids) {
                if (!gdt_seen_fids.insert(cur_fid).second) {
                    continue;
                }
                TDF_Label cur_flab = get_face_label(cur_fid);
                // Validate B-Rep surface-type compatibility on every member face so cylindrical
                // tolerances never attach to flat planes and flatness never attaches to curved surfaces.
                const TopoDS_Face& target_face = TopoDS::Face(face_map(static_cast<int>(cur_fid)));
                BRepAdaptor_Surface surf(target_face, Standard_False);
                GeomAbs_SurfaceType st = surf.GetType();
                if (g.gdt_type == 0 && st != GeomAbs_Plane) {
                    throw std::runtime_error(
                        "E_INVALID_INPUT|PMI Flatness requires a planar B-Rep face (face_id=" +
                        std::to_string(cur_fid) + ")");
                }
                if ((g.gdt_type == 2 || g.gdt_type == 3 || g.gdt_type == 10 || g.gdt_type == 11)
                    && st == GeomAbs_Plane) {
                    throw std::runtime_error(
                        "E_INVALID_INPUT|PMI circular/cylindrical/runout tolerance cannot attach to a planar B-Rep face (face_id=" +
                        std::to_string(cur_fid) + ")");
                }
                gdt_face_seq.Append(cur_flab);
            }
            TDF_Label gt_lab = dimtol_tool->AddGeomTolerance();
            if (gt_lab.IsNull()) {
                throw std::runtime_error("E_IO|OCCT XCAF AddGeomTolerance returned null label");
            }
            Handle(XCAFDimTolObjects_GeomToleranceObject) gobj =
                new XCAFDimTolObjects_GeomToleranceObject();
            gobj->SetType(map_pmi_gdt_type(g.gdt_type));
            gobj->SetValue(g.tolerance_mm);
            bool diametral = (g.gdt_type == 9 || g.gdt_type == 10);
            const std::string& note = g.note;
            if (!diametral && g.gdt_type == 7) {
                const TopoDS_Face& target_face = TopoDS::Face(face_map(static_cast<int>(g.face_id)));
                BRepAdaptor_Surface surf(target_face, Standard_False);
                if (surf.GetType() == GeomAbs_Cylinder &&
                    (note.find("\xC3\x98") != std::string::npos || note.find("DIA") != std::string::npos)) {
                    diametral = true;
                }
            }
            gobj->SetTypeOfValue(
                diametral ? XCAFDimTolObjects_GeomToleranceTypeValue_Diameter
                          : XCAFDimTolObjects_GeomToleranceTypeValue_None);
            // Set material condition modifier via SetMaterialRequirementModifier ONLY (never also
            // calling AddModifier for M/L, which causes OCCT 7.9.3 to emit duplicate enum tokens).
            if ((g.modifier_bits & 0x01u) != 0u) {
                gobj->SetMaterialRequirementModifier(XCAFDimTolObjects_GeomToleranceMatReqModif_M);
            } else if ((g.modifier_bits & 0x02u) != 0u) {
                gobj->SetMaterialRequirementModifier(XCAFDimTolObjects_GeomToleranceMatReqModif_L);
            }
            if ((g.modifier_bits & 0x04u) != 0u) {
                gobj->AddModifier(XCAFDimTolObjects_GeomToleranceModif_Statistical_Tolerance);
            }
            if ((g.modifier_bits & 0x08u) != 0u) {
                gobj->AddModifier(XCAFDimTolObjects_GeomToleranceModif_Free_State);
            }
            if ((g.modifier_bits & 0x10u) != 0u) {
                gobj->AddModifier(XCAFDimTolObjects_GeomToleranceModif_Tangent_Plane);
            }
            if (!note.empty()) {
                gobj->SetSemanticName(new TCollection_HAsciiString(note.c_str()));
            }
            Handle(XCAFDoc_GeomTolerance) gt_attr = XCAFDoc_GeomTolerance::Set(gt_lab);
            if (!gt_attr.IsNull()) {
                gt_attr->SetObject(gobj);
            }
            if (gdt_face_seq.Length() == 1) {
                dimtol_tool->SetGeomTolerance(gdt_face_seq.Value(1), gt_lab);
            } else {
                dimtol_tool->SetGeomTolerance(gdt_face_seq, gt_lab);
            }

            std::string dref = trim_ascii(g.datum_letter);
            if (!dref.empty()) {
                std::vector<std::string> resolved_letters;
                if (datum_face_labels.find(dref) != datum_face_labels.end()) {
                    resolved_letters.push_back(dref);
                } else {
                    // Support composite datum reference frames such as "A-B" or "A|B|C".
                    std::string tok;
                    auto flush_tok = [&]() {
                        std::string t = trim_ascii(tok);
                        tok.clear();
                        if (t.empty()) {
                            return;
                        }
                        if (datum_face_labels.find(t) == datum_face_labels.end()) {
                            throw std::runtime_error(
                                "E_INVALID_INPUT|PMI GD&T references unregistered datum '" + dref + "'");
                        }
                        resolved_letters.push_back(t);
                    };
                    for (char ch : dref) {
                        if (ch == '-' || ch == '|' || ch == '/' || ch == ',' || ch == ' ') {
                            flush_tok();
                        } else {
                            tok.push_back(ch);
                        }
                    }
                    flush_tok();
                    if (resolved_letters.empty()) {
                        throw std::runtime_error(
                            "E_INVALID_INPUT|PMI GD&T references unregistered datum '" + dref + "'");
                    }
                }
                int pos = 1;
                for (const std::string& letter : resolved_letters) {
                    TDF_Label dlab = get_or_create_datum_slot(letter, pos);
                    dimtol_tool->SetDatumToGeomTol(dlab, gt_lab);
                    ++pos;
                }
            }
        }

        // Ensure standalone datums not referenced by any GD&T are still emitted as DATUM/DATUM_FEATURE.
        for (const std::string& letter : datum_letter_order) {
            if (registered_datum_letters.find(letter) == registered_datum_letters.end()) {
                (void)get_or_create_datum_slot(letter, 1);
            }
        }

        // 3. Register native OCCT XCAF semantic dimensional tolerances (`XCAFDimTolObjects_DimensionObject`)
        //    emitting ISO 10303-242 `DIMENSIONAL_SIZE` / `DIMENSIONAL_LOCATION` / `ANGULAR_*` +
        //    `PLUS_MINUS_TOLERANCE` / `TOLERANCE_VALUE` (or lower/upper range bounds) in strict SI
        //    (`mm` for linear/diameter/radius, `rad` for angular).
        for (const auto& dim : dims) {
            if (dim.first_face_ids.empty()) {
                throw std::runtime_error(
                    "E_INVALID_INPUT|PMI dimension requires at least one explicit first_face_id");
            }
            const bool is_location = (dim.dim_kind == 3u || dim.dim_kind == 5u);
            if (is_location && dim.second_face_ids.empty()) {
                throw std::runtime_error(
                    "E_INVALID_INPUT|PMI location dimension requires at least one explicit second_face_id");
            }
            const XCAFDimTolObjects_DimensionType xcaf_dim_type = map_pmi_dim_kind(dim.dim_kind);
            Handle(XCAFDimTolObjects_DimensionObject) dobj =
                new XCAFDimTolObjects_DimensionObject();
            dobj->SetType(xcaf_dim_type);

            if (dim.has_range) {
                if (!std::isfinite(dim.lower_limit_si) || !std::isfinite(dim.upper_limit_si) ||
                    dim.lower_limit_si > dim.upper_limit_si) {
                    throw std::runtime_error(
                        "E_INVALID_INPUT|PMI range dimension bounds must be finite with lower <= upper");
                }
                if (!is_location && dim.lower_limit_si <= 0.0) {
                    throw std::runtime_error(
                        "E_INVALID_INPUT|PMI size range dimension lower limit must be > 0");
                }
                dobj->SetLowerBound(dim.lower_limit_si);
                dobj->SetUpperBound(dim.upper_limit_si);
            } else if (dim.has_nominal) {
                if (!std::isfinite(dim.nominal_si)) {
                    throw std::runtime_error("E_INVALID_INPUT|PMI dimension nominal_si must be finite");
                }
                if (!is_location && dim.nominal_si <= 0.0) {
                    throw std::runtime_error(
                        "E_INVALID_INPUT|PMI size dimension nominal_si must be > 0");
                }
                dobj->SetValue(dim.nominal_si);
                if (dim.has_plus_minus) {
                    if (!std::isfinite(dim.lower_tol_si) || !std::isfinite(dim.upper_tol_si) ||
                        dim.lower_tol_si > dim.upper_tol_si) {
                        throw std::runtime_error(
                            "E_INVALID_INPUT|PMI dimension plus/minus tolerances must be finite with lower <= upper");
                    }
                    // OCCT XCAF convention: SetLowerTolValue takes the negated signed lower
                    // deviation so STEPCAFControl_Writer emits exact ISO 10303-242 signed
                    // `TOLERANCE_VALUE(lower_tol_si, upper_tol_si)`.
                    const double xcaf_lo =
                        (std::abs(dim.lower_tol_si) < 1e-15) ? 0.0 : -dim.lower_tol_si;
                    const double xcaf_hi =
                        (std::abs(dim.upper_tol_si) < 1e-15) ? 0.0 : dim.upper_tol_si;
                    dobj->SetLowerTolValue(xcaf_lo);
                    dobj->SetUpperTolValue(xcaf_hi);
                }
            } else {
                throw std::runtime_error(
                    "E_INVALID_INPUT|PMI dimension must specify either nominal_si or range limits");
            }

            if (!dim.name.empty()) {
                dobj->SetSemanticName(new TCollection_HAsciiString(dim.name.c_str()));
            }

            TDF_LabelSequence first_seq;
            std::set<uint32_t> seen_first;
            for (uint32_t fid : dim.first_face_ids) {
                if (seen_first.insert(fid).second) {
                    first_seq.Append(get_face_label(fid));
                }
            }
            TDF_LabelSequence second_seq;
            std::set<uint32_t> seen_second;
            for (uint32_t fid : dim.second_face_ids) {
                if (seen_second.insert(fid).second) {
                    second_seq.Append(get_face_label(fid));
                }
            }

            TDF_Label dim_lab = dimtol_tool->AddDimension();
            if (dim_lab.IsNull()) {
                throw std::runtime_error("E_IO|OCCT XCAF AddDimension returned null label");
            }
            Handle(XCAFDoc_Dimension) dim_attr = XCAFDoc_Dimension::Set(dim_lab);
            if (!dim_attr.IsNull()) {
                dim_attr->SetObject(dobj);
            }
            dimtol_tool->SetDimension(first_seq, second_seq, dim_lab);
        }

        shape_tool->UpdateAssemblies();

        STEPCAFControl_Writer writer;
        writer.SetNameMode(Standard_True);
        writer.SetColorMode(Standard_True);
        writer.SetDimTolMode(Standard_True);
        if (!writer.Transfer(doc, STEPControl_AsIs)) {
            throw std::runtime_error("E_IO|OCCT STEPCAFControl_Writer AP242 PMI Transfer failed");
        }

        // Work around OCCT 7.9 STEPCAFControl_Writer unit defects before writing Part-21:
        // 1. OCCT can emit SI_UNIT($,.METRE.) instead of SI_UNIT(.MILLI.,.METRE.) on
        //    GeometricTolerance / ToleranceValue LENGTH_MEASURE_WITH_UNIT magnitudes even when
        //    write.step.unit=MM and XCAF length unit=MM (causing 1000x tolerance inflation).
        // 2. OCCT emits PLANE_ANGLE_UNIT() SI_UNIT($,.METRE.) instead of SI_UNIT($,.RADIAN.) inside
        //    RUNOUT_ZONE_ORIENTATION for cylindrical/diametral tolerance zones.
        Handle(StepData_StepModel) step_model = writer.ChangeWriter().Model();
        if (!step_model.IsNull()) {
            auto normalize_mwu_mm = [](const Handle(StepBasic_MeasureWithUnit)& mwu) {
                if (mwu.IsNull()) {
                    return;
                }
                Handle(StepBasic_SiUnit) si =
                    Handle(StepBasic_SiUnit)::DownCast(mwu->UnitComponent().NamedUnit());
                if (!si.IsNull() && si->Name() == StepBasic_sunMetre && !si->HasPrefix()) {
                    si->SetPrefix(StepBasic_spMilli);
                }
            };
            const Standard_Integer nb_ents = step_model->NbEntities();
            for (Standard_Integer idx = 1; idx <= nb_ents; ++idx) {
                Handle(Standard_Transient) ent = step_model->Value(idx);
                if (Handle(StepDimTol_GeometricTolerance) gt =
                        Handle(StepDimTol_GeometricTolerance)::DownCast(ent)) {
                    normalize_mwu_mm(gt->Magnitude());
                }
                if (Handle(StepShape_ToleranceValue) tv =
                        Handle(StepShape_ToleranceValue)::DownCast(ent)) {
                    normalize_mwu_mm(Handle(StepBasic_MeasureWithUnit)::DownCast(tv->LowerBound()));
                    normalize_mwu_mm(Handle(StepBasic_MeasureWithUnit)::DownCast(tv->UpperBound()));
                }
                if (Handle(StepBasic_SiUnitAndPlaneAngleUnit) pa =
                        Handle(StepBasic_SiUnitAndPlaneAngleUnit)::DownCast(ent)) {
                    if (pa->Name() == StepBasic_sunMetre) {
                        pa->SetName(StepBasic_sunRadian);
                        pa->UnSetPrefix();
                    }
                }
            }
        }

        IFSelect_ReturnStatus status = writer.Write(p.c_str());
        if (status != IFSelect_RetDone) {
            throw std::runtime_error("E_IO|OCCT STEPCAFControl_Writer AP242 PMI Write failed");
        }
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(
            std::string("E_IO|OCCT STEP AP242 PMI export error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_IO|Unknown C++ exception in export_step_ap242_semantic_pmi_file");
    }
}

void export_step_ap242_semantic_pmi_file(
    const ShapeHandle& shape,
    rust::Str path,
    rust::Str part_name,
    rust::Slice<const PmiGdtFfi> gdts,
    rust::Slice<const PmiDatumFfi> datums) {
    std::vector<PmiGdtInputCpp> gdt_vec;
    gdt_vec.reserve(gdts.size());
    for (const auto& g : gdts) {
        PmiGdtInputCpp item;
        item.gdt_type = g.gdt_type;
        item.tolerance_mm = g.tolerance_mm;
        item.face_id = g.face_id;
        item.datum_letter = to_std_string(g.datum_letter);
        item.note = to_std_string(g.note);
        item.modifier_bits = 0u;
        gdt_vec.push_back(std::move(item));
    }
    std::vector<PmiDatumInputCpp> datum_vec;
    datum_vec.reserve(datums.size());
    for (const auto& d : datums) {
        PmiDatumInputCpp item;
        item.letter = to_std_string(d.letter);
        item.face_id = d.face_id;
        datum_vec.push_back(std::move(item));
    }
    std::vector<PmiDimInputCpp> empty_dims;
    export_step_ap242_semantic_pmi_impl(
        shape,
        to_std_string(path),
        to_std_string(part_name),
        gdt_vec,
        datum_vec,
        empty_dims);
}

std::unique_ptr<AssemblyStepBuilder> new_assembly_step_builder(rust::Str assembly_name) {
    std::string name_copy = to_std_string(assembly_name);
    OcctScopedLock lock(g_occt_kernel_mutex, "NewAssemblyStepBuilder");
    try {
        auto b = std::make_unique<AssemblyStepBuilder>();
        b->assembly_name = std::move(name_copy);
        return b;
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(
            std::string("E_OPERATION_FAILED|OCCT AssemblyStepBuilder init error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in new_assembly_step_builder");
    }
}

void add_assembly_step_part(
    AssemblyStepBuilder& builder,
    const ShapeHandle& shape,
    rust::Str name,
    float r,
    float g,
    float b,
    float a) {
    std::string part_name = to_std_string(name);
    OcctScopedLock lock(g_occt_kernel_mutex, "AddAssemblyStepPart");
    try {
        if (shape.shape.IsNull()) {
            return;
        }
        AssemblyStepPartEntry entry;
        entry.shape = shape.shape;
        entry.name = std::move(part_name);
        entry.r = std::isfinite(r) ? std::clamp(r, 0.0f, 1.0f) : 0.7f;
        entry.g = std::isfinite(g) ? std::clamp(g, 0.0f, 1.0f) : 0.7f;
        entry.b = std::isfinite(b) ? std::clamp(b, 0.0f, 1.0f) : 0.7f;
        entry.a = std::isfinite(a) ? std::clamp(a, 0.0f, 1.0f) : 1.0f;
        const uint64_t part_bytes =
            shape.estimated_retire_bytes() + static_cast<uint64_t>(entry.name.size());
        builder.parts.push_back(std::move(entry));
        builder.estimated_bytes += part_bytes;
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(
            std::string("E_OPERATION_FAILED|OCCT add_assembly_step_part error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in add_assembly_step_part");
    }
}

void write_assembly_step_builder(AssemblyStepBuilder& builder, rust::Str path) {
    std::string p = to_std_string(path);
    std::string root_name = sanitize_step_name(
        builder.assembly_name,
        stem_from_path(p, "Hainbuch_Assembly"));
    OcctScopedLock kernel_lock(g_occt_kernel_mutex, "ExportAssemblySTEP");
    if (builder.parts.empty()) {
        throw std::runtime_error("E_NULL_SHAPE|Cannot export empty assembly to STEP");
    }
    try {
        std::lock_guard<std::mutex> lock(g_occt_exchange_mutex);
        silence_occt_stdout();
        STEPControl_Controller::Init();

        Handle(XCAFApp_Application) app = XCAFApp_Application::GetApplication();
        if (app.IsNull()) {
            throw std::runtime_error("E_IO|OCCT XCAFApp_Application::GetApplication returned null");
        }
        Handle(TDocStd_Document) doc;
        app->NewDocument("MDTV-XCAF", doc);
        if (doc.IsNull()) {
            throw std::runtime_error("E_IO|OCCT XCAF NewDocument failed");
        }
        // Explicitly declare millimeter length units on the XCAF document so XCAF PMI and
        // geometry share a consistent millimeter unit basis.
        XCAFDoc_DocumentTool::SetLengthUnit(doc, 1.0, UnitsMethods_LengthUnit_Millimeter);

        struct DocCloser {
            Handle(XCAFApp_Application) app;
            Handle(TDocStd_Document) doc;
            ~DocCloser() {
                try {
                    OcctScopedLock lock(g_occt_kernel_mutex);
                    if (!app.IsNull() && !doc.IsNull()) {
                        app->Close(doc);
                    }
                    doc.Nullify();
                    app.Nullify();
                } catch (...) {
                }
            }
        } doc_guard{app, doc};

        Handle(XCAFDoc_ShapeTool) shape_tool = XCAFDoc_DocumentTool::ShapeTool(doc->Main());
        Handle(XCAFDoc_ColorTool) color_tool = XCAFDoc_DocumentTool::ColorTool(doc->Main());
        if (shape_tool.IsNull() || color_tool.IsNull()) {
            throw std::runtime_error("E_IO|OCCT XCAF ShapeTool or ColorTool is null");
        }

        TDF_Label root_label = shape_tool->NewShape();
        if (root_label.IsNull()) {
            throw std::runtime_error("E_IO|OCCT XCAF NewShape returned null root label");
        }
        TDataStd_Name::Set(root_label, TCollection_ExtendedString(root_name.c_str(), Standard_True));

        size_t part_idx = 0;
        size_t added_count = 0;
        for (const auto& part : builder.parts) {
            ++part_idx;
            TopoDS_Shape flat = flatten_shape(part.shape);
            if (flat.IsNull()) {
                continue;
            }
            std::string fallback_name = "Part_" + std::to_string(part_idx);
            std::string clean_name = sanitize_step_name(part.name, fallback_name);

            // Deep-copy each part's TopoDS_Shape so distinct assembly parts sharing an
            // identical TShape never collide on the same XCAF label and overwrite names/colors.
            BRepBuilderAPI_Copy unique_copy(flat, Standard_True);
            TopoDS_Shape unique_shape = (unique_copy.IsDone() && !unique_copy.Shape().IsNull())
                ? unique_copy.Shape()
                : flat;

            // makeAssembly = Standard_False keeps multi-body parts as single leaf parts
            // instead of expanding into anonymous nested sub-assemblies.
            TDF_Label part_label = shape_tool->AddShape(unique_shape, Standard_False);
            if (part_label.IsNull()) {
                throw std::runtime_error("E_IO|OCCT XCAF AddShape returned null part label");
            }
            TDataStd_Name::Set(part_label, TCollection_ExtendedString(clean_name.c_str(), Standard_True));

            Quantity_Color col(
                static_cast<Standard_Real>(part.r),
                static_cast<Standard_Real>(part.g),
                static_cast<Standard_Real>(part.b),
                Quantity_TOC_sRGB);
            color_tool->SetColor(part_label, col, XCAFDoc_ColorSurf);
            color_tool->SetColor(part_label, col, XCAFDoc_ColorGen);

            TDF_Label comp_label = shape_tool->AddComponent(root_label, part_label, TopLoc_Location());
            if (comp_label.IsNull()) {
                throw std::runtime_error("E_IO|OCCT XCAF AddComponent returned null component label");
            }
            TDataStd_Name::Set(comp_label, TCollection_ExtendedString(clean_name.c_str(), Standard_True));
            ++added_count;
        }

        if (added_count == 0) {
            throw std::runtime_error("E_EMPTY|Assembly STEP builder contains no valid shapes to export");
        }

        shape_tool->UpdateAssemblies();

        Interface_Static::SetCVal("write.step.schema", "AP214IS");
        Interface_Static::SetCVal("write.step.unit", "MM");
        Interface_Static::SetCVal("write.step.product.name", root_name.c_str());

        STEPCAFControl_Writer writer;
        writer.SetColorMode(Standard_True);
        writer.SetNameMode(Standard_True);
        writer.SetLayerMode(Standard_False);
        if (!writer.Transfer(doc, STEPControl_AsIs)) {
            throw std::runtime_error("E_IO|OCCT XDE STEP assembly transfer failed");
        }
        if (writer.Write(p.c_str()) != IFSelect_RetDone) {
            throw std::runtime_error("E_IO|OCCT XDE STEP assembly write failed: " + p);
        }
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(std::string("E_IO|OCCT XDE STEP assembly export error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_IO|Unknown C++ exception in write_assembly_step_builder");
    }
}

static TopoDS_Shape promote_shells_to_solids(const TopoDS_Shape& input, double sew_tol);

struct StepImportClassificationCpp {
    uint32_t classification_code = 0; // 0=CleanSingleSolid, 1=CleanMultiSolid, 2=ShellOnly, 3=SolidWithSupplementalSurfaces, 4=AmbiguousMixedGeometry
    uint32_t solid_count = 0;
    uint32_t primary_shell_count = 0;
    uint32_t primary_open_shell_count = 0;
    uint32_t primary_face_count = 0;
    uint32_t supplemental_shell_count = 0;
    uint32_t supplemental_open_shell_count = 0;
    uint32_t supplemental_closed_shell_count = 0;
    uint32_t supplemental_face_count = 0;
    uint32_t wireframe_edge_count = 0;
    uint32_t advanced_brep_rep_count = 0;
    uint32_t manifold_surface_rep_count = 0;
    uint32_t geom_bounded_surface_rep_count = 0;
    uint32_t shell_based_surface_model_count = 0;
    double primary_solid_area_mm2 = 0.0;
    double supplemental_area_mm2 = 0.0;
    double raw_compound_volume_mm3 = 0.0;
    double raw_compound_area_mm2 = 0.0;
    bool has_supplemental_bbox = false;
    double supplemental_bbox_min_mm[3] = {0.0, 0.0, 0.0};
    double supplemental_bbox_max_mm[3] = {0.0, 0.0, 0.0};
    std::vector<std::string> supplemental_entity_names;
    std::vector<std::string> ambiguity_reasons;
};

static std::unique_ptr<ShapeHandle> finalize_open_surface_shape(
    const TopoDS_Shape& in,
    const char* op) {
    if (in.IsNull()) {
        throw std::runtime_error(std::string("E_NULL_SHAPE|") + op + ": Ergebnis ist leer");
    }
    TopoDS_Shape s = in;
    BRepCheck_Analyzer analyzer(s);
    if (!analyzer.IsValid()) {
        const ShapeFixBudgetCpp budget = compute_shape_fix_budget_for_shape(s);
        Handle(ShapeFix_Shape) fix = new ShapeFix_Shape(s);
        apply_shape_fix_budget(fix, budget);
        fix->Perform();
        if (!fix->Shape().IsNull() && BRepCheck_Analyzer(fix->Shape()).IsValid()) {
            s = fix->Shape();
        } else {
            throw std::runtime_error(
                std::string("E_INVALID_SHAPE|") + op +
                ": ungueltige offene Flaechengeometrie (BRepCheck)");
        }
    }
    TopTools_IndexedMapOfShape faces;
    TopExp::MapShapes(s, TopAbs_FACE, faces);
    if (faces.Extent() == 0) {
        throw std::runtime_error(std::string("E_NO_SOLID|") + op + ": keine Flaechengeometrie");
    }
    return std::make_unique<ShapeHandle>(s);
}

static std::unique_ptr<ShapeHandle> import_step_classified_impl(
    const std::string& p,
    StepImportClassificationCpp& cls,
    std::unique_ptr<ShapeHandle>* supplemental_out = nullptr) {
    OcctScopedLock kernel_lock(g_occt_kernel_mutex, "ImportSTEP");
    try {
        std::lock_guard<std::mutex> lock(g_occt_exchange_mutex);
        silence_occt_stdout();
        STEPControl_Reader reader;
        IFSelect_ReturnStatus st = reader.ReadFile(p.c_str());
        if (st != IFSelect_RetDone) {
            throw std::runtime_error("E_IO|OCCT STEP read failed: " + p);
        }
        reader.TransferRoots();
        TopoDS_Shape raw = reader.OneShape();
        if (raw.IsNull()) {
            throw std::runtime_error("E_NULL_SHAPE|Imported STEP file contained no valid geometry");
        }

        // Measure raw unseparated compound volume & surface area for Vorher/Nachher diagnostics.
        {
            const gp_Pnt ref_pt = shape_bbox_center_safe(raw);
            GProp_GProps raw_vp;
            compute_volume_props_accurate(raw, raw_vp, ref_pt, false, false);
            cls.raw_compound_volume_mm3 = std::isfinite(raw_vp.Mass()) ? std::abs(raw_vp.Mass()) : 0.0;
            GProp_GProps raw_sp;
            BRepGProp::SurfaceProperties(raw, raw_sp);
            cls.raw_compound_area_mm2 = std::isfinite(raw_sp.Mass()) ? std::abs(raw_sp.Mass()) : 0.0;
        }

        // Collect STEP entity provenance from StepModel + Transfer_TransientProcess so standalone
        // open shells/faces originating from MANIFOLD_SURFACE_SHAPE_REPRESENTATION,
        // GEOMETRICALLY_BOUNDED_SURFACE_SHAPE_REPRESENTATION, or SHELL_BASED_SURFACE_MODEL
        // are distinguished rigorously from unattributed/broken shells.
        TopTools_MapOfShape supplemental_surface_shapes;
        std::set<const TopoDS_TShape*> supplemental_tshapes;
        std::set<std::string> seen_supp_names;

        auto record_supp_shape = [&](const TopoDS_Shape& sh) {
            if (sh.IsNull()) {
                return;
            }
            supplemental_surface_shapes.Add(sh);
            if (!sh.TShape().IsNull()) {
                supplemental_tshapes.insert(sh.TShape().get());
            }
            for (TopExp_Explorer ex(sh, TopAbs_SHELL); ex.More(); ex.Next()) {
                supplemental_surface_shapes.Add(ex.Current());
                if (!ex.Current().TShape().IsNull()) {
                    supplemental_tshapes.insert(ex.Current().TShape().get());
                }
            }
            for (TopExp_Explorer ex(sh, TopAbs_FACE); ex.More(); ex.Next()) {
                supplemental_surface_shapes.Add(ex.Current());
                if (!ex.Current().TShape().IsNull()) {
                    supplemental_tshapes.insert(ex.Current().TShape().get());
                }
            }
        };

        auto is_from_supplemental_rep = [&](const TopoDS_Shape& sh) -> bool {
            if (sh.IsNull()) {
                return false;
            }
            if (supplemental_surface_shapes.Contains(sh)) {
                return true;
            }
            if (!sh.TShape().IsNull() && supplemental_tshapes.count(sh.TShape().get()) > 0) {
                return true;
            }
            int face_total = 0;
            int face_matched = 0;
            for (TopExp_Explorer ex(sh, TopAbs_FACE); ex.More(); ex.Next()) {
                ++face_total;
                const TopoDS_Shape& f = ex.Current();
                if (supplemental_surface_shapes.Contains(f) ||
                    (!f.TShape().IsNull() && supplemental_tshapes.count(f.TShape().get()) > 0)) {
                    ++face_matched;
                }
            }
            return face_total > 0 && face_matched == face_total;
        };

        Handle(StepData_StepModel) model = reader.StepModel();
        Handle(Transfer_TransientProcess) tp;
        if (!reader.WS().IsNull() && !reader.WS()->TransferReader().IsNull()) {
            tp = reader.WS()->TransferReader()->TransientProcess();
        }
        if (!model.IsNull()) {
            const Standard_Integer nb = model->NbEntities();
            for (Standard_Integer idx = 1; idx <= nb; ++idx) {
                Handle(Standard_Transient) ent = model->Value(idx);
                if (ent.IsNull()) {
                    continue;
                }
                if (Handle(StepShape_AdvancedBrepShapeRepresentation) absr =
                        Handle(StepShape_AdvancedBrepShapeRepresentation)::DownCast(ent)) {
                    cls.advanced_brep_rep_count++;
                } else if (Handle(StepShape_ManifoldSurfaceShapeRepresentation) mssr =
                        Handle(StepShape_ManifoldSurfaceShapeRepresentation)::DownCast(ent)) {
                    cls.manifold_surface_rep_count++;
                    if (!tp.IsNull()) {
                        record_supp_shape(TransferBRep::ShapeResult(tp, mssr));
                        for (Standard_Integer ii = 1; ii <= mssr->NbItems(); ++ii) {
                            Handle(StepRepr_RepresentationItem) item = mssr->ItemsValue(ii);
                            if (!item.IsNull()) {
                                record_supp_shape(TransferBRep::ShapeResult(tp, item));
                            }
                        }
                    }
                } else if (Handle(StepShape_GeometricallyBoundedSurfaceShapeRepresentation) gbsr =
                        Handle(StepShape_GeometricallyBoundedSurfaceShapeRepresentation)::DownCast(ent)) {
                    cls.geom_bounded_surface_rep_count++;
                    if (!tp.IsNull()) {
                        record_supp_shape(TransferBRep::ShapeResult(tp, gbsr));
                        for (Standard_Integer ii = 1; ii <= gbsr->NbItems(); ++ii) {
                            Handle(StepRepr_RepresentationItem) item = gbsr->ItemsValue(ii);
                            if (!item.IsNull()) {
                                record_supp_shape(TransferBRep::ShapeResult(tp, item));
                            }
                        }
                    }
                } else if (Handle(StepShape_ShellBasedSurfaceModel) sbsm =
                        Handle(StepShape_ShellBasedSurfaceModel)::DownCast(ent)) {
                    cls.shell_based_surface_model_count++;
                    if (!sbsm->Name().IsNull()) {
                        std::string nm = sbsm->Name()->ToCString();
                        if (!nm.empty() && seen_supp_names.insert(nm).second) {
                            cls.supplemental_entity_names.push_back(nm);
                        }
                    }
                    if (!tp.IsNull()) {
                        record_supp_shape(TransferBRep::ShapeResult(tp, sbsm));
                        for (Standard_Integer bi = 1; bi <= sbsm->NbSbsmBoundary(); ++bi) {
                            StepShape_Shell sh_sel = sbsm->SbsmBoundaryValue(bi);
                            if (!sh_sel.Value().IsNull()) {
                                record_supp_shape(TransferBRep::ShapeResult(tp, sh_sel.Value()));
                            }
                        }
                    }
                }
            }
        }

        // Partition transferred B-Rep into solids vs standalone shells/faces/wires.
        TopTools_IndexedMapOfShape solid_map;
        TopExp::MapShapes(raw, TopAbs_SOLID, solid_map);

        TopTools_IndexedMapOfShape standalone_shell_map;
        for (TopExp_Explorer ex(raw, TopAbs_SHELL, TopAbs_SOLID); ex.More(); ex.Next()) {
            standalone_shell_map.Add(ex.Current());
        }

        TopTools_IndexedMapOfShape standalone_face_map;
        for (TopExp_Explorer ex(raw, TopAbs_FACE, TopAbs_SHELL); ex.More(); ex.Next()) {
            standalone_face_map.Add(ex.Current());
        }

        TopTools_IndexedMapOfShape wireframe_edge_map;
        for (TopExp_Explorer ex(raw, TopAbs_EDGE, TopAbs_FACE); ex.More(); ex.Next()) {
            wireframe_edge_map.Add(ex.Current());
        }
        cls.wireframe_edge_count = static_cast<uint32_t>(wireframe_edge_map.Extent());

        // Case A: Zero solids in raw STEP -> handle closed-shell promotion OR preserve shell-only geometry!
        if (solid_map.Extent() == 0) {
            uint32_t open_standalone = 0;
            uint32_t closed_standalone = 0;
            for (Standard_Integer i = 1; i <= standalone_shell_map.Extent(); ++i) {
                if (BRep_Tool::IsClosed(standalone_shell_map(i))) {
                    closed_standalone++;
                } else {
                    open_standalone++;
                }
            }
            if (open_standalone == 0 && closed_standalone > 0 && standalone_face_map.Extent() == 0) {
                TopoDS_Shape promoted = promote_shells_to_solids(raw, 1e-4);
                TopTools_IndexedMapOfShape promoted_solids;
                TopExp::MapShapes(promoted, TopAbs_SOLID, promoted_solids);
                if (promoted_solids.Extent() > 0) {
                    auto handle = finalize_solid(promoted, "ImportStep");
                    TopTools_IndexedMapOfShape fin_solids, fin_shells, fin_faces;
                    TopExp::MapShapes(handle->shape, TopAbs_SOLID, fin_solids);
                    TopExp::MapShapes(handle->shape, TopAbs_SHELL, fin_shells);
                    TopExp::MapShapes(handle->shape, TopAbs_FACE, fin_faces);
                    cls.solid_count = static_cast<uint32_t>(fin_solids.Extent());
                    cls.primary_shell_count = static_cast<uint32_t>(fin_shells.Extent());
                    cls.primary_open_shell_count = 0;
                    cls.primary_face_count = static_cast<uint32_t>(fin_faces.Extent());
                    GProp_GProps sp;
                    BRepGProp::SurfaceProperties(handle->shape, sp);
                    cls.primary_solid_area_mm2 = std::isfinite(sp.Mass()) ? std::abs(sp.Mass()) : 0.0;
                    cls.classification_code = (cls.solid_count > 1) ? 1u : 0u;
                    return handle;
                }
            }

            if (standalone_shell_map.Extent() == 0 && standalone_face_map.Extent() == 0) {
                throw std::runtime_error(
                    "E_NO_SOLID|ImportStep: STEP-Datei enthaelt keine Volumen- oder Flaechengeometrie");
            }

            BRep_Builder sb;
            TopoDS_Compound surf_comp;
            sb.MakeCompound(surf_comp);
            for (Standard_Integer i = 1; i <= standalone_shell_map.Extent(); ++i) {
                sb.Add(surf_comp, standalone_shell_map(i));
            }
            for (Standard_Integer i = 1; i <= standalone_face_map.Extent(); ++i) {
                sb.Add(surf_comp, standalone_face_map(i));
            }
            TopoDS_Shape surf_shape =
                (standalone_shell_map.Extent() == 1 && standalone_face_map.Extent() == 0)
                    ? standalone_shell_map(1)
                    : TopoDS_Shape(surf_comp);
            auto handle = finalize_open_surface_shape(surf_shape, "ImportStepShellOnly");
            TopTools_IndexedMapOfShape fin_shells, fin_faces;
            TopExp::MapShapes(handle->shape, TopAbs_SHELL, fin_shells);
            TopExp::MapShapes(handle->shape, TopAbs_FACE, fin_faces);
            uint32_t fin_open = 0;
            for (Standard_Integer i = 1; i <= fin_shells.Extent(); ++i) {
                if (!BRep_Tool::IsClosed(fin_shells(i))) {
                    fin_open++;
                }
            }
            cls.classification_code = 2u; // ShellOnly
            cls.solid_count = 0;
            cls.primary_shell_count = static_cast<uint32_t>(fin_shells.Extent());
            cls.primary_open_shell_count = fin_open;
            cls.primary_face_count = static_cast<uint32_t>(fin_faces.Extent());
            GProp_GProps sp;
            BRepGProp::SurfaceProperties(handle->shape, sp);
            cls.primary_solid_area_mm2 = std::isfinite(sp.Mass()) ? std::abs(sp.Mass()) : 0.0;
            return handle;
        }

        // Case B & C: One or more solids present — build clean solid-only primary B-Rep so
        // supplemental open shells or stray construction wireframes never pollute volume, area,
        // CoG, bounding box, or watertightness.
        TopoDS_Shape primary_solids_shape;
        if (solid_map.Extent() == 1) {
            primary_solids_shape = solid_map(1);
        } else {
            BRep_Builder sb;
            TopoDS_Compound comp;
            sb.MakeCompound(comp);
            for (Standard_Integer i = 1; i <= solid_map.Extent(); ++i) {
                sb.Add(comp, solid_map(i));
            }
            primary_solids_shape = comp;
        }
        auto handle = finalize_solid(primary_solids_shape, "ImportStep");

        TopTools_IndexedMapOfShape fin_solids, fin_shells, fin_faces;
        TopExp::MapShapes(handle->shape, TopAbs_SOLID, fin_solids);
        TopExp::MapShapes(handle->shape, TopAbs_SHELL, fin_shells);
        TopExp::MapShapes(handle->shape, TopAbs_FACE, fin_faces);
        uint32_t fin_open = 0;
        for (Standard_Integer i = 1; i <= fin_shells.Extent(); ++i) {
            if (!BRep_Tool::IsClosed(fin_shells(i))) {
                fin_open++;
            }
        }
        GProp_GProps solid_sp;
        BRepGProp::SurfaceProperties(handle->shape, solid_sp);
        cls.solid_count = static_cast<uint32_t>(fin_solids.Extent());
        cls.primary_shell_count = static_cast<uint32_t>(fin_shells.Extent());
        cls.primary_open_shell_count = fin_open;
        cls.primary_face_count = static_cast<uint32_t>(fin_faces.Extent());
        cls.primary_solid_area_mm2 = std::isfinite(solid_sp.Mass()) ? std::abs(solid_sp.Mass()) : 0.0;

        if (standalone_shell_map.Extent() == 0 && standalone_face_map.Extent() == 0) {
            cls.classification_code = (cls.solid_count > 1) ? 1u : 0u;
            return handle;
        }

        // Mixed geometry: analyze every standalone shell & standalone face outside solids.
        uint32_t supp_shells = static_cast<uint32_t>(standalone_shell_map.Extent());
        uint32_t supp_open_shells = 0;
        uint32_t supp_closed_shells = 0;
        uint32_t supp_faces = static_cast<uint32_t>(standalone_face_map.Extent());
        uint32_t unmatched_provenance_items = 0;
        double supp_area = 0.0;

        for (Standard_Integer i = 1; i <= standalone_shell_map.Extent(); ++i) {
            const TopoDS_Shape& sh = standalone_shell_map(i);
            if (BRep_Tool::IsClosed(sh)) {
                supp_closed_shells++;
            } else {
                supp_open_shells++;
            }
            TopTools_IndexedMapOfShape sh_faces;
            TopExp::MapShapes(sh, TopAbs_FACE, sh_faces);
            supp_faces += static_cast<uint32_t>(sh_faces.Extent());
            GProp_GProps ssp;
            BRepGProp::SurfaceProperties(sh, ssp);
            if (std::isfinite(ssp.Mass())) {
                supp_area += std::abs(ssp.Mass());
            }
            if (!is_from_supplemental_rep(sh)) {
                unmatched_provenance_items++;
            }
        }
        for (Standard_Integer i = 1; i <= standalone_face_map.Extent(); ++i) {
            const TopoDS_Shape& f = standalone_face_map(i);
            GProp_GProps fsp;
            BRepGProp::SurfaceProperties(f, fsp);
            if (std::isfinite(fsp.Mass())) {
                supp_area += std::abs(fsp.Mass());
            }
            if (!is_from_supplemental_rep(f)) {
                unmatched_provenance_items++;
            }
        }

        cls.supplemental_shell_count = supp_shells;
        cls.supplemental_open_shell_count = supp_open_shells;
        cls.supplemental_closed_shell_count = supp_closed_shells;
        cls.supplemental_face_count = supp_faces;
        cls.supplemental_area_mm2 = supp_area;

        // Preserve the separated supplemental/mixed surface geometry cleanly (for provenance,
        // bounding-box reporting, tessellation preview, or re-export) rather than discarding it.
        {
            BRep_Builder supp_builder;
            TopoDS_Compound supp_comp;
            supp_builder.MakeCompound(supp_comp);
            for (Standard_Integer i = 1; i <= standalone_shell_map.Extent(); ++i) {
                supp_builder.Add(supp_comp, standalone_shell_map(i));
            }
            for (Standard_Integer i = 1; i <= standalone_face_map.Extent(); ++i) {
                supp_builder.Add(supp_comp, standalone_face_map(i));
            }
            TopoDS_Shape supp_raw =
                (standalone_shell_map.Extent() == 1 && standalone_face_map.Extent() == 0)
                    ? standalone_shell_map(1)
                    : TopoDS_Shape(supp_comp);
            Bnd_Box supp_box;
            BRepBndLib::AddOptimal(supp_raw, supp_box, Standard_False, Standard_False);
            if (supp_box.IsVoid()) {
                BRepBndLib::Add(supp_raw, supp_box);
            }
            if (!supp_box.IsVoid()) {
                double sx0 = 0.0, sy0 = 0.0, sz0 = 0.0, sx1 = 0.0, sy1 = 0.0, sz1 = 0.0;
                supp_box.Get(sx0, sy0, sz0, sx1, sy1, sz1);
                if (std::isfinite(sx0) && std::isfinite(sy0) && std::isfinite(sz0) &&
                    std::isfinite(sx1) && std::isfinite(sy1) && std::isfinite(sz1)) {
                    cls.has_supplemental_bbox = true;
                    cls.supplemental_bbox_min_mm[0] = sx0;
                    cls.supplemental_bbox_min_mm[1] = sy0;
                    cls.supplemental_bbox_min_mm[2] = sz0;
                    cls.supplemental_bbox_max_mm[0] = sx1;
                    cls.supplemental_bbox_max_mm[1] = sy1;
                    cls.supplemental_bbox_max_mm[2] = sz1;
                }
            }
            if (supplemental_out != nullptr) {
                try {
                    *supplemental_out =
                        finalize_open_surface_shape(supp_raw, "ImportStepSupplemental");
                } catch (...) {
                    // Never abort a valid primary solid import if a construction patch has minor
                    // BRepCheck blemishes; preserve the raw OCCT supplemental shape intact.
                    *supplemental_out = std::make_unique<ShapeHandle>(supp_raw);
                }
            }
        }

        constexpr double kMaxSupplementalAreaRatio = 0.05; // 5% of primary solid surface area
        const double area_ratio =
            (cls.primary_solid_area_mm2 > 1e-6) ? (supp_area / cls.primary_solid_area_mm2) : 1.0;

        if (supp_closed_shells > 0) {
            cls.ambiguity_reasons.push_back(
                "Standalone closed shell(s) outside MANIFOLD_SOLID_BREP detected (" +
                std::to_string(supp_closed_shells) + ")");
        }
        if (unmatched_provenance_items > 0) {
            cls.ambiguity_reasons.push_back(
                std::to_string(unmatched_provenance_items) +
                " standalone shell/face item(s) lack explicit MANIFOLD_SURFACE_SHAPE_REPRESENTATION / SHELL_BASED_SURFACE_MODEL provenance");
        }
        if (area_ratio > kMaxSupplementalAreaRatio) {
            std::ostringstream oss;
            oss.imbue(std::locale::classic());
            oss << std::fixed << std::setprecision(2)
                << "Standalone surface area (" << supp_area << " mm^2 = " << (area_ratio * 100.0)
                << "% of primary solid area) exceeds 5.00% supplemental construction threshold";
            cls.ambiguity_reasons.push_back(oss.str());
        }

        if (cls.ambiguity_reasons.empty()) {
            cls.classification_code = 3u; // SolidWithSupplementalSurfaces
        } else {
            cls.classification_code = 4u; // AmbiguousMixedGeometry
        }
        return handle;
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(std::string("E_IO|OCCT STEP import error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_IO|Unknown C++ exception in import_step_file");
    }
}

std::unique_ptr<ShapeHandle> import_step_file(rust::Str path) {
    StepImportClassificationCpp cls;
    return import_step_classified_impl(to_std_string(path), cls);
}

static TopoDS_Shape promote_shells_to_solids(const TopoDS_Shape& input, double sew_tol) {
    if (input.IsNull()) {
        return input;
    }
    int existing_solids = 0;
    for (TopExp_Explorer exp(input, TopAbs_SOLID); exp.More(); exp.Next()) {
        existing_solids++;
    }
    if (existing_solids > 0) {
        return input;
    }

    TopoDS_Shape working = input;
    int shell_count = 0;
    for (TopExp_Explorer exp(working, TopAbs_SHELL); exp.More(); exp.Next()) {
        shell_count++;
    }
    if (shell_count == 0) {
        BRepBuilderAPI_Sewing sewer(sew_tol);
        sewer.Add(working);
        sewer.Perform();
        TopoDS_Shape sewed = sewer.SewedShape();
        if (!sewed.IsNull()) {
            working = sewed;
        }
    }

    std::vector<TopoDS_Shell> shells;
    for (TopExp_Explorer exp(working, TopAbs_SHELL); exp.More(); exp.Next()) {
        TopoDS_Shell shell = TopoDS::Shell(exp.Current());
        BRepCheck_Analyzer chk(shell);
        if (!chk.IsValid()) {
            const ShapeFixBudgetCpp sh_budget = compute_shape_fix_budget_for_shape(shell);
            Handle(ShapeFix_Shape) fix = new ShapeFix_Shape(shell);
            apply_shape_fix_budget(fix, sh_budget);
            fix->Perform();
            TopoDS_Shape fixed = fix->Shape();
            if (!fixed.IsNull()) {
                for (TopExp_Explorer fexp(fixed, TopAbs_SHELL); fexp.More(); fexp.Next()) {
                    shells.push_back(TopoDS::Shell(fexp.Current()));
                }
                continue;
            }
        }
        shells.push_back(shell);
    }

    int solid_count = 0;
    TopoDS_Shape assembled = assemble_solids_with_cavities(shells, &solid_count);
    if (solid_count >= 1 && !assembled.IsNull()) {
        return assembled;
    }
    return working;
}

std::unique_ptr<ShapeHandle> import_iges_shape(rust::Str path) {
    OcctScopedLock kernel_lock(g_occt_kernel_mutex, "ImportIGES");
    try {
        std::lock_guard<std::mutex> lock(g_occt_exchange_mutex);
        silence_occt_stdout();
        IGESControl_Reader reader;
        std::string p = to_std_string(path);
        IFSelect_ReturnStatus st = reader.ReadFile(p.c_str());
        if (st != IFSelect_RetDone) {
            throw std::runtime_error("E_IO|OCCT IGES read failed: " + p);
        }
        reader.TransferRoots();
        TopoDS_Shape s = reader.OneShape();
        if (s.IsNull()) {
            throw std::runtime_error("E_NULL_SHAPE|Imported IGES file contained no valid geometry");
        }
        const ShapeFixBudgetCpp iges_budget = compute_shape_fix_budget_for_shape(s);
        Handle(ShapeFix_Shape) healer = new ShapeFix_Shape(s);
        apply_shape_fix_budget(healer, iges_budget);
        healer->Perform();
        if (!healer->Shape().IsNull()) {
            s = healer->Shape();
        }
        s = promote_shells_to_solids(s, 1e-4);
        return finalize_solid(s, "ImportIges");
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(std::string("E_IO|OCCT IGES import error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_IO|Unknown C++ exception in import_iges_shape");
    }
}

std::unique_ptr<ShapeHandle> import_brep_shape(rust::Str path) {
    OcctScopedLock lock(g_occt_kernel_mutex, "ImportBREP");
    try {
        std::string p = to_std_string(path);
        BRep_Builder builder;
        TopoDS_Shape s;
        if (!BRepTools::Read(s, p.c_str(), builder) || s.IsNull()) {
            throw std::runtime_error("E_IO|OCCT BREP read failed: " + p);
        }
        s = promote_shells_to_solids(s, 1e-4);
        return finalize_solid(s, "ImportBrep");
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(std::string("E_IO|OCCT BREP import error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_IO|Unknown C++ exception in import_brep_shape");
    }
}

std::unique_ptr<ShapeHandle> import_stl_shape_scaled(rust::Str path, double scale_factor) {
    static constexpr std::streamoff MAX_STL_FILE_BYTES = 50LL * 1024LL * 1024LL; // 50 MiB
    static constexpr int MAX_STL_TRIANGLES = 100000;

    if (!std::isfinite(scale_factor) || scale_factor <= 1e-4 || scale_factor > 1e4) {
        throw std::runtime_error(
            "E_INVALID_INPUT|STL scale_factor must be finite and in (1e-4, 1e4]");
    }
    occt_throw_if_cancelled("ImportSTL");
    std::string p = to_std_string(path);

    // Guard 1 (pure filesystem pre-check outside OCCT mutex): verify file opens and size <= 50 MiB
    // before acquiring `g_occt_kernel_mutex` to prevent I/O stalls from blocking other kernel callers.
    {
        std::ifstream ifs(p, std::ios::binary | std::ios::ate);
        if (!ifs.is_open()) {
            throw std::runtime_error("E_IO|OCCT STL read failed: " + p);
        }
        std::streamoff file_size = ifs.tellg();
        if (file_size < 0) {
            throw std::runtime_error("E_IO|OCCT STL read failed: " + p);
        }
        if (file_size > MAX_STL_FILE_BYTES) {
            throw std::runtime_error(
                "E_INVALID_INPUT|STL file exceeds maximum allowed size of 50 MiB");
        }
    }

    OcctScopedLock kernel_lock(g_occt_kernel_mutex, "ImportSTL");
    try {
        std::lock_guard<std::mutex> lock(g_occt_exchange_mutex);
        silence_occt_stdout();

        // Guard 2: Load triangulation via RWStl first and reject meshes > 100,000 triangles
        // before BRep topology creation / BRepBuilderAPI_Sewing (prevents CPU/memory DoS).
        Handle(Poly_Triangulation) tri = RWStl::ReadFile(p.c_str());
        if (tri.IsNull() || tri->NbTriangles() <= 0) {
            throw std::runtime_error("E_IO|OCCT STL read failed: " + p);
        }
        if (tri->NbTriangles() > MAX_STL_TRIANGLES) {
            throw std::runtime_error(
                "E_INVALID_INPUT|STL mesh exceeds maximum allowed 100000 triangles (got " +
                std::to_string(tri->NbTriangles()) + ")");
        }

        StlAPI_Reader reader;
        TopoDS_Shape raw;
        if (!reader.Read(raw, p.c_str()) || raw.IsNull()) {
            throw std::runtime_error("E_IO|OCCT STL read failed: " + p);
        }

        // Double-check face count before Sewing (e.g., multi-solid ASCII STLs).
        int face_count = 0;
        for (TopExp_Explorer fexp(raw, TopAbs_FACE); fexp.More(); fexp.Next()) {
            if (++face_count > MAX_STL_TRIANGLES) {
                throw std::runtime_error(
                    "E_INVALID_INPUT|STL mesh exceeds maximum allowed 100000 triangles");
            }
        }

        // Apply uniform scale (e.g., 25.4 for inch -> mm) prior to Sewing so tolerances
        // and volume checks operate in consistent millimeter space.
        if (std::abs(scale_factor - 1.0) > 1e-12) {
            gp_Trsf trsf;
            trsf.SetScale(gp_Pnt(0.0, 0.0, 0.0), scale_factor);
            BRepBuilderAPI_Transform xform(raw, trsf, Standard_True);
            if (!xform.IsDone() || xform.Shape().IsNull()) {
                throw std::runtime_error("E_OPERATION_FAILED|OCCT STL scale transform failed");
            }
            raw = xform.Shape();
        }

        BRepBuilderAPI_Sewing sewer(1e-4);
        sewer.Add(raw);
        sewer.Perform();
        TopoDS_Shape sewed = sewer.SewedShape();
        if (sewed.IsNull() || sewer.NbFreeEdges() > 0) {
            throw std::runtime_error("E_INVALID_INPUT|STL mesh is not a closed watertight solid");
        }

        std::vector<TopoDS_Shell> shells;
        for (TopExp_Explorer exp(sewed, TopAbs_SHELL); exp.More(); exp.Next()) {
            TopoDS_Shell shell = TopoDS::Shell(exp.Current());
            if (!BRep_Tool::IsClosed(shell)) {
                throw std::runtime_error("E_INVALID_INPUT|STL mesh is not a closed watertight solid");
            }
            BRepCheck_Analyzer chk(shell);
            if (!chk.IsValid()) {
                const ShapeFixBudgetCpp stl_sh_budget = compute_shape_fix_budget_for_shape(shell);
                Handle(ShapeFix_Shape) fix = new ShapeFix_Shape(shell);
                apply_shape_fix_budget(fix, stl_sh_budget);
                fix->Perform();
                if (!fix->Shape().IsNull()) {
                    for (TopExp_Explorer sexp(fix->Shape(), TopAbs_SHELL); sexp.More(); sexp.Next()) {
                        TopoDS_Shell fixed_sh = TopoDS::Shell(sexp.Current());
                        if (!BRep_Tool::IsClosed(fixed_sh)) {
                            throw std::runtime_error(
                                "E_INVALID_INPUT|STL mesh is not a closed watertight solid");
                        }
                        shells.push_back(fixed_sh);
                    }
                    continue;
                }
            }
            shells.push_back(shell);
        }
        int outer_solid_count = 0;
        TopoDS_Shape result = assemble_solids_with_cavities(shells, &outer_solid_count);
        if (outer_solid_count == 0 || result.IsNull()) {
            throw std::runtime_error("E_INVALID_INPUT|STL mesh is not a closed watertight solid");
        }

        GProp_GProps vprops;
        BRepGProp::VolumeProperties(result, vprops);
        if (std::isfinite(vprops.Mass()) && vprops.Mass() < -1e-6) {
            result.Reverse();
            BRepGProp::VolumeProperties(result, vprops);
        }
        if (!std::isfinite(vprops.Mass()) || vprops.Mass() < 1e-6) {
            throw std::runtime_error("E_INVALID_INPUT|STL mesh is not a closed watertight solid");
        }

        BRepCheck_Analyzer analyzer(result);
        if (!analyzer.IsValid()) {
            const ShapeFixBudgetCpp stl_fin_budget = compute_shape_fix_budget_for_shape(result);
            Handle(ShapeFix_Shape) fix_final = new ShapeFix_Shape(result);
            apply_shape_fix_budget(fix_final, stl_fin_budget);
            fix_final->Perform();
            if (!fix_final->Shape().IsNull()) {
                result = fix_final->Shape();
            }
            BRepCheck_Analyzer recheck(result);
            if (!recheck.IsValid()) {
                throw std::runtime_error(
                    "E_INVALID_SHAPE|Imported STL solid failed BRepCheck_Analyzer validation");
            }
        }

        // Merge coplanar adjacent STL triangles into clean unified planar B-Rep faces.
        // Guarded by full feature/tolerance-budget preservation gate (solid count, bbox, volume, area, tol).
        try {
            const ShapeFixBudgetCpp stl_uni_budget = compute_shape_fix_budget_for_shape(result);
            const ShapePreservationSnapshotCpp pre_stl = capture_preservation_snapshot(result, 1e-6);
            if (pre_stl.solid_count == outer_solid_count && pre_stl.volume_mm3 > 1e-6) {
                ShapeUpgrade_UnifySameDomain unify(result, Standard_True, Standard_True, Standard_False);
                unify.SetSafeInputMode(Standard_True);
                unify.SetLinearTolerance(std::min(1e-4, stl_uni_budget.max_tol_mm));
                unify.SetAngularTolerance(1e-4);
                unify.Build();
                const TopoDS_Shape& unified = unify.Shape();
                if (!unified.IsNull() && BRepCheck_Analyzer(unified).IsValid()) {
                    const ShapePreservationSnapshotCpp post_stl =
                        capture_preservation_snapshot(unified, 1e-6);
                    if (check_shape_preservation(
                            pre_stl, post_stl, std::max(1e-4, stl_uni_budget.max_tol_mm), false)) {
                        result = unified;
                    }
                }
            }
        } catch (const Standard_Failure&) {
            // Keep pre-unification valid solid on OCCT unification error.
        } catch (...) {
            // Keep pre-unification valid solid on unexpected error.
        }

        return std::make_unique<ShapeHandle>(result);
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(std::string("E_IO|OCCT STL import error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_IO|Unknown C++ exception in import_stl_shape_scaled");
    }
}

std::unique_ptr<ShapeHandle> import_stl_shape(rust::Str path) {
    return import_stl_shape_scaled(path, 1.0);
}

void export_stl_file(const ShapeHandle& shape, rust::Str path, double deflection) {
    OcctScopedLock lock(g_occt_kernel_mutex, "ExportSTL");
    if (shape.shape.IsNull()) {
        throw std::runtime_error("E_NULL_SHAPE|Cannot export empty shape to STL");
    }
    if (!is_valid_pos(deflection, 1e-5)) {
        throw std::runtime_error("E_INVALID_INPUT|STL deflection must be finite and > 0");
    }
    try {
        // Purge stale cached triangulation so STL export strictly respects the requested deflection.
        BRepTools::Clean(shape.shape);
        IMeshTools_Parameters mesh_params;
        mesh_params.Deflection = deflection;
        mesh_params.Angle = 0.25;
        mesh_params.MinSize = std::max(deflection * 0.08, 1e-4);
        mesh_params.Relative = Standard_False;
        mesh_params.InParallel = Standard_True;
        mesh_params.InternalVerticesMode = Standard_True;
        mesh_params.ControlSurfaceDeflection = Standard_True;
        occt_throw_if_cancelled("ExportSTL");
        Handle(Message_ProgressIndicator) prog;
        BRepMesh_IncrementalMesh mesher(shape.shape, mesh_params, make_cancel_progress_range(prog));
        occt_throw_if_cancelled("ExportSTL");
        if (!mesher.IsDone()) {
            Handle(Message_ProgressIndicator) prog2;
            mesher.Perform(make_cancel_progress_range(prog2));
            occt_throw_if_cancelled("ExportSTL");
        }
        StlAPI_Writer writer;
        writer.ASCIIMode() = false;
        std::string p = to_std_string(path);
        if (!writer.Write(shape.shape, p.c_str())) {
            throw std::runtime_error("E_IO|OCCT STL write failed: " + p);
        }
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(std::string("E_IO|OCCT STL export error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_IO|Unknown C++ exception in export_stl_file");
    }
}

void export_iges_file(const ShapeHandle& shape, rust::Str path) {
    OcctScopedLock kernel_lock(g_occt_kernel_mutex, "ExportIGES");
    if (shape.shape.IsNull()) {
        throw std::runtime_error("E_NULL_SHAPE|Cannot export empty shape to IGES");
    }
    try {
        std::lock_guard<std::mutex> lock(g_occt_exchange_mutex);
        silence_occt_stdout();
        IGESControl_Writer writer;
        writer.AddShape(shape.shape);
        writer.ComputeModel();
        std::string p = to_std_string(path);
        if (!writer.Write(p.c_str())) {
            throw std::runtime_error("E_IO|OCCT IGES write failed: " + p);
        }
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(std::string("E_IO|OCCT IGES export error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_IO|Unknown C++ exception in export_iges_file");
    }
}

void export_brep_file(const ShapeHandle& shape, rust::Str path) {
    OcctScopedLock lock(g_occt_kernel_mutex, "ExportBREP");
    if (shape.shape.IsNull()) {
        throw std::runtime_error("E_NULL_SHAPE|Cannot export empty shape to BREP");
    }
    try {
        std::string p = to_std_string(path);
        if (!BRepTools::Write(shape.shape, p.c_str())) {
            throw std::runtime_error("E_IO|OCCT BREP write failed: " + p);
        }
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(std::string("E_IO|OCCT BREP export error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_IO|Unknown C++ exception in export_brep_file");
    }
}

// Clears purely transient OCCT runtime TShape flags (`Checked` and `Modified`) on a
// standalone deep-copied shape before canonical ASCII B-Rep serialization so `export_brep_ascii`
// and `canonical_brep_sha256` remain strictly invariant to read-only `tessellate()`,
// `BRepTools::Clean()`, `BRepCheck_Analyzer`, and incremental `RebuildCache` reuse.
static void canonicalize_transient_tshape_flags(TopoDS_Shape& s) {
    if (s.IsNull()) {
        return;
    }
    const Handle(TopoDS_TShape)& ts = s.TShape();
    if (!ts.IsNull()) {
        ts->Checked(Standard_False);
        ts->Modified(Standard_False);
    }
    for (TopoDS_Iterator it(s, Standard_False, Standard_False); it.More(); it.Next()) {
        TopoDS_Shape child = it.Value();
        canonicalize_transient_tshape_flags(child);
    }
}

rust::String export_brep_ascii(const ShapeHandle& shape) {
    std::string brep_str;
    {
        OcctScopedLock lock(g_occt_kernel_mutex, "ExportBREPAscii");
        if (shape.shape.IsNull()) {
            throw std::runtime_error("E_NULL_SHAPE|Cannot serialize empty shape to BREP");
        }
        try {
            // Deep-copy & strip transient display triangulations and transient runtime TShape flags
            // so the analytical B-Rep serialization depends strictly on exact geometry & topology,
            // independent of tessellation deflection, read-only audits, or cache reuse history.
            BRepBuilderAPI_Copy copier(shape.shape, true, false);
            if (!copier.IsDone() || copier.Shape().IsNull()) {
                throw std::runtime_error("E_IO|OCCT BREP ASCII copy failed");
            }
            TopoDS_Shape clean = copier.Shape();
            BRepTools::Clean(clean);
            canonicalize_transient_tshape_flags(clean);
            std::ostringstream oss;
            oss.imbue(std::locale::classic());
            BRepTools::Write(clean, oss);
            brep_str = oss.str();
        } catch (const Standard_Failure& ex) {
            throw std::runtime_error(std::string("E_IO|OCCT BREP ASCII export error: ") + occt_err_msg(ex));
        } catch (const std::exception&) {
            throw;
        } catch (...) {
            throw std::runtime_error("E_IO|Unknown C++ exception in export_brep_ascii");
        }
    }
    // UTF-8 validation & Rust String allocation happen strictly outside `g_occt_kernel_mutex`.
    return rust::String(brep_str);
}

std::unique_ptr<ShapeHandle> transform_shape(
    const ShapeHandle& shape,
    double tx, double ty, double tz,
    double rx_deg, double ry_deg, double rz_deg) {
    OcctScopedLock lock(g_occt_kernel_mutex, "TransformShape");
    if (shape.shape.IsNull()) {
        throw std::runtime_error("E_NULL_SHAPE|Cannot transform empty shape");
    }
    if (!is_valid_coord(tx) || !is_valid_coord(ty) || !is_valid_coord(tz) ||
        !std::isfinite(rx_deg) || !std::isfinite(ry_deg) || !std::isfinite(rz_deg)) {
        throw std::runtime_error("E_INVALID_INPUT|Transform translation and rotation must be finite");
    }
    try {
        constexpr double kDeg2Rad = 3.14159265358979323846 / 180.0;
        gp_Trsf rot_x, rot_y, rot_z, tr;
        if (std::abs(rx_deg) > 1e-9) {
            rot_x.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(1, 0, 0)), rx_deg * kDeg2Rad);
        }
        if (std::abs(ry_deg) > 1e-9) {
            rot_y.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 1, 0)), ry_deg * kDeg2Rad);
        }
        if (std::abs(rz_deg) > 1e-9) {
            rot_z.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), rz_deg * kDeg2Rad);
        }
        tr.SetTranslation(gp_Vec(tx, ty, tz));
        gp_Trsf full = tr * rot_z * rot_y * rot_x;
        BRepBuilderAPI_Transform xform(shape.shape, full, true);
        if (!xform.IsDone() || xform.Shape().IsNull()) {
            throw std::runtime_error("E_OPERATION_FAILED|Shape transformation failed");
        }
        auto res = std::make_unique<ShapeHandle>(xform.Shape());
        TopTools_IndexedMapOfShape in_faces, out_faces;
        TopExp::MapShapes(shape.shape, TopAbs_FACE, in_faces);
        TopExp::MapShapes(res->shape, TopAbs_FACE, out_faces);
        for (int i = 1; i <= in_faces.Extent(); ++i) {
            const TopTools_ListOfShape& mods = xform.Modified(in_faces(i));
            bool mapped = false;
            uint32_t split_idx = 0;
            for (TopTools_ListOfShape::Iterator it(mods); it.More(); it.Next()) {
                int oid = out_faces.FindIndex(it.Value());
                if (oid >= 1) {
                    res->face_history.push_back(
                        {static_cast<uint32_t>(oid), 7, static_cast<uint32_t>(i), split_idx++});
                    mapped = true;
                }
            }
            if (!mapped) {
                int direct = out_faces.FindIndex(in_faces(i));
                if (direct >= 1) {
                    res->face_history.push_back(
                        {static_cast<uint32_t>(direct), 7, static_cast<uint32_t>(i), 0});
                } else if (in_faces.Extent() == out_faces.Extent()) {
                    res->face_history.push_back(
                        {static_cast<uint32_t>(i), 7, static_cast<uint32_t>(i), 0});
                }
            }
        }
        return res;
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(std::string("E_OPERATION_FAILED|OCCT Transform error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in transform_shape");
    }
}

std::unique_ptr<ShapeHandle> combine_compound(
    const ShapeHandle& a,
    const ShapeHandle& b) {
    OcctScopedLock lock(g_occt_kernel_mutex, "CombineCompound");
    if (a.shape.IsNull() && b.shape.IsNull()) {
        throw std::runtime_error("E_NULL_SHAPE|CombineCompound: beide Quellgeometrien sind leer");
    }
    try {
        BRep_Builder builder;
        TopoDS_Compound comp;
        builder.MakeCompound(comp);
        if (!a.shape.IsNull()) {
            BRepBuilderAPI_Copy cp_a(a.shape, Standard_True, Standard_False);
            if (!cp_a.IsDone() || cp_a.Shape().IsNull()) {
                throw std::runtime_error("E_OPERATION_FAILED|OCCT CombineCompound deep copy of A failed");
            }
            append_flattened(builder, comp, cp_a.Shape());
        }
        if (!b.shape.IsNull()) {
            BRepBuilderAPI_Copy cp_b(b.shape, Standard_True, Standard_False);
            if (!cp_b.IsDone() || cp_b.Shape().IsNull()) {
                throw std::runtime_error("E_OPERATION_FAILED|OCCT CombineCompound deep copy of B failed");
            }
            append_flattened(builder, comp, cp_b.Shape());
        }
        return std::make_unique<ShapeHandle>(comp);
    } OCCT_FFI_CATCH_ALL("E_OPERATION_FAILED", "CombineCompound")
}

CollisionResult check_collision(
    const ShapeHandle& a,
    const ShapeHandle& b) {
    try {
        OcctScopedLock lock(g_occt_kernel_mutex);
        CollisionResult res{};
        res.min_distance_mm = 1e9;
        res.interferes = false;
        res.interference_volume_mm3 = 0.0;
        if (a.shape.IsNull() || b.shape.IsNull()) {
            return res;
        }
        try {
            gp_Vec fo_shift(0.0, 0.0, 0.0);
            const bool use_fo = compute_floating_origin_shift(a.shape, &b.shape, nullptr, fo_shift);
            const TopoDS_Shape work_a = use_fo ? translate_shape_exact(a.shape, -fo_shift) : a.shape;
            const TopoDS_Shape work_b = use_fo ? translate_shape_exact(b.shape, -fo_shift) : b.shape;
            const double sx = use_fo ? fo_shift.X() : 0.0;
            const double sy = use_fo ? fo_shift.Y() : 0.0;
            const double sz = use_fo ? fo_shift.Z() : 0.0;

            BRepExtrema_DistShapeShape dist(work_a, work_b);
            if (dist.IsDone() && dist.NbSolution() > 0) {
                res.min_distance_mm = dist.Value();
                gp_Pnt pa = dist.PointOnShape1(1);
                gp_Pnt pb = dist.PointOnShape2(1);
                res.pa_x = pa.X() + sx; res.pa_y = pa.Y() + sy; res.pa_z = pa.Z() + sz;
                res.pb_x = pb.X() + sx; res.pb_y = pb.Y() + sy; res.pb_z = pb.Z() + sz;
            }
            if (res.min_distance_mm < 1e-2) {
                TopoDS_Shape common_shape;
                if (run_single_boolean_nondestructive<BRepAlgoAPI_Common>(
                        work_a, work_b, 1e-5, common_shape)) {
                    GProp_GProps vprops(shape_bbox_center_safe(common_shape));
                    BRepGProp::VolumeProperties(common_shape, vprops);
                    double vol = std::isfinite(vprops.Mass()) ? std::abs(vprops.Mass()) : 0.0;
                    if (vol > 1e-2) {
                        res.interferes = true;
                        res.interference_volume_mm3 = vol;
                        res.min_distance_mm = 0.0;
                        gp_Pnt com = vprops.CentreOfMass();
                        res.pa_x = com.X() + sx; res.pa_y = com.Y() + sy; res.pa_z = com.Z() + sz;
                        res.pb_x = com.X() + sx; res.pb_y = com.Y() + sy; res.pb_z = com.Z() + sz;
                    }
                }
            }
        } catch (const Standard_Failure&) {
            // Keep conservative distance result without unwinding across FFI
        } catch (...) {
            // Keep conservative distance result without unwinding across FFI
        }
        return res;
    } catch (...) {
        CollisionResult fallback{};
        fallback.min_distance_mm = 1e9;
        fallback.interferes = false;
        fallback.interference_volume_mm3 = 0.0;
        return fallback;
    }
}

static bool collect_hlr_segments(
    const TopoDS_Shape& compound,
    double deflection,
    rust::Vec<float>& out_xy,
    double& min_x, double& min_y,
    double& max_x, double& max_y,
    bool& any_pt) {
    if (occt_is_cancelled()) {
        return false;
    }
    if (compound.IsNull()) {
        return true;
    }
    BRepLib::BuildCurves3d(compound);
    if (occt_is_cancelled()) {
        return false;
    }
    for (TopExp_Explorer exp(compound, TopAbs_EDGE); exp.More(); exp.Next()) {
        if (occt_is_cancelled()) {
            return false;
        }
        try {
            TopoDS_Edge edge = TopoDS::Edge(exp.Current());
            if (BRep_Tool::Degenerated(edge)) {
                continue;
            }
            TopLoc_Location edge_loc;
            Standard_Real c_first = 0.0, c_last = 0.0;
            Handle(Geom_Curve) geom_curve = BRep_Tool::Curve(edge, edge_loc, c_first, c_last);
            if (geom_curve.IsNull()) {
                continue;
            }
            BRepAdaptor_Curve curve(edge);
            if (!curve.Is3DCurve()) {
                continue;
            }
            GCPnts_UniformDeflection disc(curve, std::max(0.05, deflection), true);
            if (!disc.IsDone() || disc.NbPoints() < 2) {
                continue;
            }
            int np = disc.NbPoints();
            for (int k = 1; k < np; ++k) {
                if ((k & 63) == 0 && occt_is_cancelled()) {
                    return false;
                }
                gp_Pnt p0 = disc.Value(k);
                gp_Pnt p1 = disc.Value(k + 1);
                double x0 = p0.X(), y0 = p0.Y();
                double x1 = p1.X(), y1 = p1.Y();
                if ((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0) < 1e-6) {
                    continue;
                }
                out_xy.push_back(static_cast<float>(x0));
                out_xy.push_back(static_cast<float>(y0));
                out_xy.push_back(static_cast<float>(x1));
                out_xy.push_back(static_cast<float>(y1));
                if (!any_pt) {
                    min_x = max_x = x0;
                    min_y = max_y = y0;
                    any_pt = true;
                }
                min_x = std::min({min_x, x0, x1});
                max_x = std::max({max_x, x0, x1});
                min_y = std::min({min_y, y0, y1});
                max_y = std::max({max_y, y0, y1});
            }
        } catch (const Standard_Failure&) {
            continue;
        }
    }
    return !occt_is_cancelled();
}

HlrProjectionResult project_hlr_view(
    const ShapeHandle& shape,
    double dir_x, double dir_y, double dir_z,
    double up_x, double up_y, double up_z,
    double deflection) {
    try {
        if (occt_is_cancelled()) {
            return HlrProjectionResult{};
        }
        OcctScopedLock lock(g_occt_kernel_mutex, "ProjectHLR");
        HlrProjectionResult out{};
        if (occt_is_cancelled() ||
            shape.shape.IsNull() ||
            !is_valid_dir(dir_x, dir_y, dir_z) ||
            !std::isfinite(up_x) || !std::isfinite(up_y) || !std::isfinite(up_z) ||
            !std::isfinite(deflection) || !(deflection > 0.0)) {
            return out;
        }
        gp_Vec vdir(dir_x, dir_y, dir_z);
        gp_Dir zdir(vdir);
        gp_Vec upv(up_x, up_y, up_z);
        gp_Vec xvec = upv.Crossed(gp_Vec(zdir));
        double xmag = xvec.Magnitude();
        if (!std::isfinite(xmag) || !(xmag >= 1e-9)) {
            gp_Vec alt = std::abs(zdir.Y()) < 0.9 ? gp_Vec(0, 1, 0) : gp_Vec(1, 0, 0);
            xvec = alt.Crossed(gp_Vec(zdir));
        }
        gp_Dir xdir(xvec);
        gp_Ax2 ax2(gp_Pnt(0, 0, 0), zdir, xdir);
        HLRAlgo_Projector proj(ax2);

        Handle(HLRBRep_Algo) hlr = new HLRBRep_Algo();
        hlr->Add(shape.shape);
        hlr->Projector(proj);
        if (occt_is_cancelled()) {
            return HlrProjectionResult{};
        }
        hlr->Update();
        if (occt_is_cancelled()) {
            return HlrProjectionResult{};
        }
        hlr->Hide();
        if (occt_is_cancelled()) {
            return HlrProjectionResult{};
        }

        HLRBRep_HLRToShape hlr_shapes(hlr);
        double min_x = 0.0, min_y = 0.0, max_x = 0.0, max_y = 0.0;
        bool any_pt = false;
        if (!collect_hlr_segments(hlr_shapes.VCompound(), deflection, out.visible_xy, min_x, min_y, max_x, max_y, any_pt) ||
            !collect_hlr_segments(hlr_shapes.OutLineVCompound(), deflection, out.visible_xy, min_x, min_y, max_x, max_y, any_pt) ||
            !collect_hlr_segments(hlr_shapes.Rg1LineVCompound(), deflection, out.visible_xy, min_x, min_y, max_x, max_y, any_pt) ||
            !collect_hlr_segments(hlr_shapes.HCompound(), deflection, out.hidden_xy, min_x, min_y, max_x, max_y, any_pt) ||
            !collect_hlr_segments(hlr_shapes.OutLineHCompound(), deflection, out.hidden_xy, min_x, min_y, max_x, max_y, any_pt)) {
            return HlrProjectionResult{};
        }

        out.min_x = min_x;
        out.min_y = min_y;
        out.max_x = max_x;
        out.max_y = max_y;
        return out;
    } catch (const OcctCancelledError&) {
        return HlrProjectionResult{};
    } catch (const Standard_Failure&) {
        return HlrProjectionResult{};
    } catch (...) {
        return HlrProjectionResult{};
    }
}

rust::Vec<uint8_t> classify_points_in_solid(
    const ShapeHandle& shape,
    rust::Slice<const double> pts_xyz) {
    const size_t n = pts_xyz.size() / 3;
    try {
        if (occt_is_cancelled()) {
            return rust::Vec<uint8_t>();
        }
        OcctScopedLock lock(g_occt_kernel_mutex, "ClassifyPointsInSolid");
        if (occt_is_cancelled()) {
            return rust::Vec<uint8_t>();
        }
        rust::Vec<uint8_t> out;
        out.reserve(n);
        if (shape.shape.IsNull()) {
            for (size_t i = 0; i < n; ++i) out.push_back(0);
            return out;
        }
        try {
            BRepClass3d_SolidClassifier classifier(shape.shape);
            for (size_t i = 0; i < n; ++i) {
                if ((i & 63u) == 0u && occt_is_cancelled()) {
                    return rust::Vec<uint8_t>();
                }
                double px = pts_xyz[3 * i];
                double py = pts_xyz[3 * i + 1];
                double pz = pts_xyz[3 * i + 2];
                if (!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(pz)) {
                    out.push_back(0);
                    continue;
                }
                try {
                    gp_Pnt p(px, py, pz);
                    classifier.Perform(p, 1e-4);
                    TopAbs_State st = classifier.State();
                    out.push_back((st == TopAbs_IN || st == TopAbs_ON) ? 1 : 0);
                } catch (...) {
                    out.push_back(0);
                }
            }
            return out;
        } catch (const OcctCancelledError&) {
            return rust::Vec<uint8_t>();
        } catch (...) {
            while (out.size() < n) out.push_back(0);
            return out;
        }
    } catch (const OcctCancelledError&) {
        return rust::Vec<uint8_t>();
    } catch (...) {
        try {
            rust::Vec<uint8_t> fallback;
            fallback.reserve(n);
            for (size_t i = 0; i < n; ++i) fallback.push_back(0);
            return fallback;
        } catch (...) {
            return rust::Vec<uint8_t>();
        }
    }
}

std::unique_ptr<ShapeHandle> apply_chamfer_two_dist(
    const ShapeHandle& shape,
    rust::Slice<const uint32_t> edge_ids,
    double dist1,
    double dist2) {
    OcctScopedLock lock(g_occt_kernel_mutex, "ChamferTwoDist");
    if (shape.shape.IsNull()) {
        throw std::runtime_error("E_NULL_SHAPE|Asymmetrische Fase: Quellgeometrie ist leer");
    }
    if (!is_valid_pos(dist1, 1e-4) || !is_valid_pos(dist2, 1e-4)) {
        throw std::runtime_error("E_INVALID_PARAM|Chamfer-Abstände müssen endlich und > 0 sein");
    }
    try {
        TopTools_IndexedMapOfShape edge_map;
        TopExp::MapShapes(shape.shape, TopAbs_EDGE, edge_map);
        if (edge_map.IsEmpty()) {
            throw std::runtime_error("E_INVALID_PARAM|Keine Kanten für asymmetrische Fase vorhanden");
        }
        TopTools_IndexedDataMapOfShapeListOfShape edge_face_map;
        TopExp::MapShapesAndAncestors(shape.shape, TopAbs_EDGE, TopAbs_FACE, edge_face_map);

        BRepFilletAPI_MakeChamfer mk(shape.shape);
        int added = 0;
        const uint32_t n_edges = safe_map_extent(edge_map);
        auto add_edge = [&](uint32_t eid) {
            if (eid < 1 || eid > n_edges) return;
            const TopoDS_Edge& e = TopoDS::Edge(edge_map(static_cast<int>(eid)));
            if (BRep_Tool::Degenerated(e)) return;
            if (!edge_face_map.Contains(e)) return;
            const TopTools_ListOfShape& faces = edge_face_map.FindFromKey(e);
            if (faces.Extent() >= 2 && !faces.First().IsSame(faces.Last())) {
                mk.Add(dist1, dist2, e, TopoDS::Face(faces.First()));
                added++;
            }
        };
        if (edge_ids.empty()) {
            for (uint32_t i = 1; i <= n_edges; ++i) {
                add_edge(i);
            }
        } else {
            std::vector<bool> seen(static_cast<size_t>(n_edges) + 1, false);
            for (uint32_t id : edge_ids) {
                if (id < 1 || id > n_edges) {
                    throw std::runtime_error("E_INVALID_PARAM|Chamfer edge_id außerhalb des gültigen Bereichs");
                }
                if (seen[id]) {
                    continue;
                }
                seen[id] = true;
                add_edge(id);
            }
        }
        if (added == 0) {
            throw std::runtime_error("E_INVALID_PARAM|Keine gültigen Kanten für asymmetrische Fase");
        }
        occt_throw_if_cancelled("ChamferTwoDist");
        Handle(Message_ProgressIndicator) prog;
        mk.Build(make_cancel_progress_range(prog));
        occt_throw_if_cancelled("ChamferTwoDist");
        if (!mk.IsDone()) {
            throw std::runtime_error("E_OP_FAILED|Asymmetrische Fase fehlgeschlagen");
        }
        Handle(BRepTools_History) fix_hist;
        auto res = finalize_solid(mk.Shape(), "apply_chamfer_two_dist", &fix_hist);
        attach_fillet_chamfer_history(*res, shape.shape, mk, edge_map, 5, fix_hist);
        return res;
    } catch (const Standard_Failure& e) {
        throw std::runtime_error(std::string("E_OP_FAILED|") + occt_err_msg(e));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OP_FAILED|Unknown C++ exception in apply_chamfer_two_dist");
    }
}

FaceFrameResult get_planar_face_frame(
    const ShapeHandle& shape,
    uint32_t face_id) {
    try {
        OcctScopedLock lock(g_occt_kernel_mutex);
        FaceFrameResult res{};
        res.valid = false;
        if (shape.shape.IsNull()) {
            return res;
        }
        TopTools_IndexedMapOfShape face_map;
        TopExp::MapShapes(shape.shape, TopAbs_FACE, face_map);
        if (!valid_map_id(face_id, face_map)) {
            return res;
        }
        const TopoDS_Face& face = TopoDS::Face(face_map(static_cast<int>(face_id)));
        BRepAdaptor_Surface surf(face);
        if (surf.GetType() != GeomAbs_Plane) {
            return res;
        }
        GProp_GProps props;
        BRepGProp::SurfaceProperties(face, props);
        gp_Pnt origin = props.CentreOfMass();

        gp_Dir n = planar_face_outward_normal(face, surf);
        // Build stable orthonormal right-handed (u, v, n) frame
        gp_Vec ref_up = std::abs(n.Y()) < 0.9 ? gp_Vec(0, 1, 0) : gp_Vec(0, 0, -1);
        gp_Vec uvec = ref_up.Crossed(gp_Vec(n));
        if (!(uvec.Magnitude() >= 1e-9)) {
            uvec = gp_Vec(1, 0, 0);
        } else {
            uvec.Normalize();
        }
        gp_Vec vvec = gp_Vec(n).Crossed(uvec);
        if (!(vvec.Magnitude() >= 1e-9)) {
            return res;
        }
        vvec.Normalize();

        res.valid = true;
        res.ox = origin.X();
        res.oy = origin.Y();
        res.oz = origin.Z();
        res.ux = uvec.X();
        res.uy = uvec.Y();
        res.uz = uvec.Z();
        res.vx = vvec.X();
        res.vy = vvec.Y();
        res.vz = vvec.Z();
        res.nx = n.X();
        res.ny = n.Y();
        res.nz = n.Z();
        return res;
    } catch (const Standard_Failure&) {
        return FaceFrameResult{};
    } catch (...) {
        return FaceFrameResult{};
    }
}

FaceFrameResult get_cylindrical_face_tangent(
    const ShapeHandle& shape,
    uint32_t face_id,
    double angle_deg) {
    try {
        OcctScopedLock lock(g_occt_kernel_mutex);
        FaceFrameResult res{};
        res.valid = false;
        if (shape.shape.IsNull() || !std::isfinite(angle_deg)) {
            return res;
        }
        TopTools_IndexedMapOfShape face_map;
        TopExp::MapShapes(shape.shape, TopAbs_FACE, face_map);
        if (!valid_map_id(face_id, face_map)) {
            return res;
        }
        const TopoDS_Face& face = TopoDS::Face(face_map(static_cast<int>(face_id)));
        BRepAdaptor_Surface surf(face);
        if (surf.GetType() != GeomAbs_Cylinder) {
            return res;
        }
        gp_Cylinder cyl = surf.Cylinder();
        double radius = cyl.Radius();
        if (!std::isfinite(radius) || !(radius >= 1e-4)) {
            return res;
        }
        gp_Pnt loc = cyl.Location();
        gp_Vec ax(cyl.Axis().Direction());
        if (!(ax.Magnitude() >= 1e-9)) {
            return res;
        }
        ax.Normalize();

        // Project face center of mass onto the cylinder axis so the tangent plane centers axially
        GProp_GProps props;
        BRepGProp::SurfaceProperties(face, props);
        gp_Pnt com = props.CentreOfMass();
        gp_Vec delta(loc, com);
        double axial_proj = delta.Dot(ax);
        gp_Pnt axis_mid(
            loc.X() + ax.X() * axial_proj,
            loc.Y() + ax.Y() * axial_proj,
            loc.Z() + ax.Z() * axial_proj);

        gp_Vec ref_v = std::abs(ax.X()) < 0.85 ? gp_Vec(1.0, 0.0, 0.0) : gp_Vec(0.0, 1.0, 0.0);
        gp_Vec e1 = ref_v - ax * ref_v.Dot(ax);
        if (!(e1.Magnitude() >= 1e-9)) {
            return res;
        }
        e1.Normalize();
        gp_Vec e2 = ax.Crossed(e1);
        if (!(e2.Magnitude() >= 1e-9)) {
            return res;
        }
        e2.Normalize();

        double rad = angle_deg * M_PI / 180.0;
        gp_Vec n = e1 * std::cos(rad) + e2 * std::sin(rad);
        if (!(n.Magnitude() >= 1e-9)) {
            return res;
        }
        n.Normalize();

        gp_Pnt origin(
            axis_mid.X() + n.X() * radius,
            axis_mid.Y() + n.Y() * radius,
            axis_mid.Z() + n.Z() * radius);

        // Right-handed frame: u x v == n, with v along cylinder axis
        gp_Vec vvec = ax;
        gp_Vec uvec = vvec.Crossed(n);
        if (!(uvec.Magnitude() >= 1e-9)) {
            return res;
        }
        uvec.Normalize();

        res.valid = true;
        res.ox = origin.X();
        res.oy = origin.Y();
        res.oz = origin.Z();
        res.ux = uvec.X();
        res.uy = uvec.Y();
        res.uz = uvec.Z();
        res.vx = vvec.X();
        res.vy = vvec.Y();
        res.vz = vvec.Z();
        res.nx = n.X();
        res.ny = n.Y();
        res.nz = n.Z();
        return res;
    } catch (const Standard_Failure&) {
        return FaceFrameResult{};
    } catch (...) {
        return FaceFrameResult{};
    }
}

FaceMeasureFfiResult measure_min_distance(
    const ShapeHandle& shape,
    uint32_t face_a,
    uint32_t face_b) {
    try {
        OcctScopedLock lock(g_occt_kernel_mutex);
        FaceMeasureFfiResult res{};
        res.valid = false;
        res.has_angle = false;
        res.angle_deg = 0.0;
        if (shape.shape.IsNull()) {
            return res;
        }
        TopTools_IndexedMapOfShape face_map;
        TopExp::MapShapes(shape.shape, TopAbs_FACE, face_map);
        if (!valid_map_id(face_a, face_map) || !valid_map_id(face_b, face_map)) {
            return res;
        }
        const TopoDS_Face& fa = TopoDS::Face(face_map(static_cast<int>(face_a)));
        const TopoDS_Face& fb = TopoDS::Face(face_map(static_cast<int>(face_b)));

        BRepExtrema_DistShapeShape dist(fa, fb);
        if (!dist.IsDone() || dist.NbSolution() == 0) {
            return res;
        }
        res.valid = true;
        res.min_distance_mm = dist.Value();
        gp_Pnt p1 = dist.PointOnShape1(1);
        gp_Pnt p2 = dist.PointOnShape2(1);
        res.p1_x = p1.X();
        res.p1_y = p1.Y();
        res.p1_z = p1.Z();
        res.p2_x = p2.X();
        res.p2_y = p2.Y();
        res.p2_z = p2.Z();

        // Extract planar normal or rotational axis direction for angle computation
        auto extract_dir = [](const TopoDS_Face& f, gp_Dir& out_dir, bool& is_plane) -> bool {
            BRepAdaptor_Surface surf(f, true);
            switch (surf.GetType()) {
                case GeomAbs_Plane: {
                    out_dir = planar_face_outward_normal(f, surf);
                    is_plane = true;
                    return true;
                }
                case GeomAbs_Cylinder:
                    out_dir = surf.Cylinder().Axis().Direction();
                    is_plane = false;
                    return true;
                case GeomAbs_Cone:
                    out_dir = surf.Cone().Axis().Direction();
                    is_plane = false;
                    return true;
                case GeomAbs_Torus:
                    out_dir = surf.Torus().Axis().Direction();
                    is_plane = false;
                    return true;
                default:
                    return false;
            }
        };

        gp_Dir da, db;
        bool plane_a = false, plane_b = false;
        if (extract_dir(fa, da, plane_a) && extract_dir(fb, db, plane_b)) {
            double abs_dot = std::clamp(std::abs(da.Dot(db)), 0.0, 1.0);
            double rad = (plane_a == plane_b) ? std::acos(abs_dot) : std::asin(abs_dot);
            res.has_angle = true;
            res.angle_deg = rad * 180.0 / M_PI;
        }
        return res;
    } catch (const Standard_Failure&) {
        return FaceMeasureFfiResult{};
    } catch (...) {
        return FaceMeasureFfiResult{};
    }
}

HlrProjectionResult section_slice_2d(
    const ShapeHandle& shape,
    double ox, double oy, double oz,
    double ux, double uy, double uz,
    double vx, double vy, double vz,
    double nx, double ny, double nz,
    double deflection) {
    try {
        OcctScopedLock lock(g_occt_kernel_mutex);
        HlrProjectionResult out{};
        if (shape.shape.IsNull() ||
            !is_valid_coord(ox) || !is_valid_coord(oy) || !is_valid_coord(oz) ||
            !is_valid_dir(ux, uy, uz) || !is_valid_dir(vx, vy, vz) || !is_valid_dir(nx, ny, nz) ||
            !std::isfinite(deflection) || !(deflection > 0.0)) {
            return out;
        }
        gp_Pnt origin(ox, oy, oz);
        gp_Dir n(nx, ny, nz);
        gp_Dir u(ux, uy, uz);
        gp_Dir v_dir(vx, vy, vz);
        if (std::abs(n.Dot(u)) >= 1.0 - 1e-6) {
            return out;
        }
        gp_Vec uvec(u), vvec(v_dir);
        if (uvec.Crossed(vvec).Magnitude() < 1e-6) {
            return out;
        }
        gp_Pln pln(gp_Ax3(origin, n, u));

        // Size cutting plane dynamically from the shape's bounding box so large models (>5 m)
        // or shapes offset far from `origin` are never silently clipped.
        double half_span = 5000.0;
        Bnd_Box sbox;
        BRepBndLib::Add(shape.shape, sbox);
        if (!sbox.IsVoid()) {
            double xmin, ymin, zmin, xmax, ymax, zmax;
            sbox.Get(xmin, ymin, zmin, xmax, ymax, zmax);
            double dx = xmax - xmin;
            double dy = ymax - ymin;
            double dz = zmax - zmin;
            double diag = std::sqrt(dx * dx + dy * dy + dz * dz);
            gp_Pnt center(0.5 * (xmin + xmax), 0.5 * (ymin + ymax), 0.5 * (zmin + zmax));
            double dist_origin = origin.Distance(center);
            if (std::isfinite(diag) && std::isfinite(dist_origin)) {
                half_span = std::max(5000.0, (diag + dist_origin) * 2.0);
            }
        }
        TopoDS_Face plane_face = BRepBuilderAPI_MakeFace(pln, -half_span, half_span, -half_span, half_span).Face();

        BRepAlgoAPI_Section sec(shape.shape, plane_face, false);
        sec.SetNonDestructive(Standard_True);
        sec.Approximation(true);
        sec.Build();
        if (!sec.IsDone()) {
            return out;
        }
        double min_x = 0.0, min_y = 0.0, max_x = 0.0, max_y = 0.0;
        bool any_pt = false;
        double defl = std::max(deflection, 0.05);
        for (TopExp_Explorer exp(sec.Shape(), TopAbs_EDGE); exp.More(); exp.Next()) {
            try {
                const TopoDS_Edge& edge = TopoDS::Edge(exp.Current());
                if (BRep_Tool::Degenerated(edge)) {
                    continue;
                }
                TopLoc_Location edge_loc;
                Standard_Real c_first = 0.0, c_last = 0.0;
                Handle(Geom_Curve) geom_curve = BRep_Tool::Curve(edge, edge_loc, c_first, c_last);
                if (geom_curve.IsNull()) {
                    continue;
                }
                BRepAdaptor_Curve curve(edge);
                if (!curve.Is3DCurve()) {
                    continue;
                }
                GCPnts_UniformDeflection disc(curve, defl);
                if (!disc.IsDone() || disc.NbPoints() < 2) {
                    continue;
                }
                for (int k = 1; k < disc.NbPoints(); ++k) {
                    gp_Pnt p0 = disc.Value(k);
                    gp_Pnt p1 = disc.Value(k + 1);
                    gp_Vec d0(origin, p0);
                    gp_Vec d1(origin, p1);
                    double x0 = d0.Dot(uvec), y0 = d0.Dot(vvec);
                    double x1 = d1.Dot(uvec), y1 = d1.Dot(vvec);
                    if ((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0) < 1e-6) {
                        continue;
                    }
                    out.visible_xy.push_back(static_cast<float>(x0));
                    out.visible_xy.push_back(static_cast<float>(y0));
                    out.visible_xy.push_back(static_cast<float>(x1));
                    out.visible_xy.push_back(static_cast<float>(y1));
                    if (!any_pt) {
                        min_x = max_x = x0;
                        min_y = max_y = y0;
                        any_pt = true;
                    }
                    min_x = std::min({min_x, x0, x1});
                    max_x = std::max({max_x, x0, x1});
                    min_y = std::min({min_y, y0, y1});
                    max_y = std::max({max_y, y0, y1});
                }
            } catch (const Standard_Failure&) {
                continue;
            }
        }
        out.min_x = min_x;
        out.min_y = min_y;
        out.max_x = max_x;
        out.max_y = max_y;
        return out;
    } catch (const Standard_Failure&) {
        return HlrProjectionResult{};
    } catch (...) {
        return HlrProjectionResult{};
    }
}

std::unique_ptr<ShapeHandle> section_half_space(
    const ShapeHandle& shape,
    double nx, double ny, double nz,
    double offset) {
    OcctScopedLock lock(g_occt_kernel_mutex, "SectionHalfSpace");
    if (shape.shape.IsNull()) {
        throw std::runtime_error("E_NULL_SHAPE|Leerer Koerper fuer Schnittansicht");
    }
    if (!is_valid_dir(nx, ny, nz) || !is_valid_coord(offset)) {
        throw std::runtime_error("E_INVALID_PARAM|Ungueltige Schnittebenen-Normale oder Offset");
    }
    try {
        gp_Vec nv(nx, ny, nz);
        double nlen = nv.Magnitude();
        if (!(nlen >= 1e-9)) {
            throw std::runtime_error("E_INVALID_PARAM|Ungueltige Schnittebenen-Normale");
        }
        nv.Scale(1.0 / nlen);
        const double scaled_offset = offset / nlen;
        gp_Dir ndir(nv);

        Bnd_Box box;
        BRepBndLib::Add(shape.shape, box);
        if (box.IsVoid()) {
            throw std::runtime_error("E_NULL_SHAPE|Leere Bounding-Box fuer Schnittansicht");
        }
        double xmin, ymin, zmin, xmax, ymax, zmax;
        box.Get(xmin, ymin, zmin, xmax, ymax, zmax);

        double min_dot = 1e30;
        double max_dot = -1e30;
        for (int ix = 0; ix < 2; ++ix) {
            for (int iy = 0; iy < 2; ++iy) {
                for (int iz = 0; iz < 2; ++iz) {
                    double px = ix ? xmax : xmin;
                    double py = iy ? ymax : ymin;
                    double pz = iz ? zmax : zmin;
                    double d = px * nv.X() + py * nv.Y() + pz * nv.Z();
                    min_dot = std::min(min_dot, d);
                    max_dot = std::max(max_dot, d);
                }
            }
        }
        if (max_dot <= scaled_offset + 1e-4) {
            auto res = copy_shape(shape);
            attach_identity_history(*res);
            return res;
        }
        if (min_dot >= scaled_offset - 1e-4) {
            throw std::runtime_error("E_NO_SOLID|Schnittebene liegt hinter gesamtem Koerper");
        }

        double cx = 0.5 * (xmin + xmax);
        double cy = 0.5 * (ymin + ymax);
        double cz = 0.5 * (zmin + zmax);
        double max_dim = std::max({xmax - xmin, ymax - ymin, zmax - zmin, 10.0});
        double span = max_dim * 4.0 + 100.0;

        gp_Vec ref_up = std::abs(ndir.Y()) < 0.9 ? gp_Vec(0, 1, 0) : gp_Vec(1, 0, 0);
        gp_Vec uvec = ref_up.Crossed(nv);
        uvec.Normalize();
        gp_Vec vvec = nv.Crossed(uvec);
        vvec.Normalize();

        double c_dot = cx * nv.X() + cy * nv.Y() + cz * nv.Z();
        gp_Vec p0 = gp_Vec(cx, cy, cz) + nv * (scaled_offset - c_dot);
        gp_Vec box_origin = p0 - uvec * span - vvec * span;

        gp_Ax2 ax2(gp_Pnt(box_origin.X(), box_origin.Y(), box_origin.Z()), ndir, gp_Dir(uvec));
        TopoDS_Shape clip_box = BRepPrimAPI_MakeBox(ax2, 2.0 * span, 2.0 * span, span).Shape();

        TopTools_ListOfShape args;
        args.Append(shape.shape);
        TopTools_ListOfShape tools;
        tools.Append(clip_box);
        BRepAlgoAPI_Cut cut_op;
        cut_op.SetArguments(args);
        cut_op.SetTools(tools);
        cut_op.SetNonDestructive(Standard_True);
        cut_op.SetRunParallel(Standard_True);
        cut_op.Build();
        if (!cut_op.IsDone() || cut_op.HasErrors() || cut_op.Shape().IsNull()) {
            throw std::runtime_error("E_OP_FAILED|OpenCASCADE Schnittoperation fehlgeschlagen");
        }
        Handle(BRepTools_History) cut_hist = cut_op.History();
        Handle(BRepTools_History) fix_hist;
        auto res = finalize_solid(cut_op.Shape(), "section_half_space", &fix_hist);
        if (!cut_hist.IsNull()) {
            Handle(BRepTools_History) combined = new BRepTools_History();
            combined->Merge(cut_hist);
            if (!fix_hist.IsNull()) {
                combined->Merge(fix_hist);
            }
            attach_brep_tools_history(*res, shape.shape, clip_box, combined);
        }
        return res;
    } catch (const Standard_Failure& e) {
        throw std::runtime_error(std::string("E_OP_FAILED|") + occt_err_msg(e));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OP_FAILED|Unknown C++ exception in section_half_space");
    }
}

static void build_axis_frame(const gp_Dir& z_dir, gp_Vec& x_vec, gp_Vec& y_vec) {
    gp_Vec z_vec(z_dir);
    gp_Vec ref_v = std::abs(z_dir.X()) < 0.85 ? gp_Vec(1.0, 0.0, 0.0) : gp_Vec(0.0, 1.0, 0.0);
    x_vec = ref_v - z_vec * ref_v.Dot(z_vec);
    x_vec.Normalize();
    y_vec = z_vec.Crossed(x_vec);
    y_vec.Normalize();
}

static TopoDS_Wire build_helix_wire(
    const gp_Pnt& origin,
    const gp_Dir& z_dir,
    const gp_Vec& x_vec,
    double radius,
    double v_start,
    double v_end,
    double du_total,
    double max_du_per_seg) {
    gp_Ax3 cyl_ax3(origin, z_dir, gp_Dir(x_vec));
    Handle(Geom_CylindricalSurface) cyl = new Geom_CylindricalSurface(cyl_ax3, radius);

    double dv_total = v_end - v_start;
    int n_segs = std::max(1, static_cast<int>(std::ceil(std::abs(du_total) / max_du_per_seg)));
    double du_step = du_total / static_cast<double>(n_segs);
    double dv_step = dv_total / static_cast<double>(n_segs);
    double seg_len_2d = std::hypot(du_step, dv_step);

    gp_Dir2d dir2d(du_total, dv_total);
    BRepBuilderAPI_MakeWire mk_wire;
    for (int i = 0; i < n_segs; ++i) {
        double u0 = static_cast<double>(i) * du_step;
        double v0 = v_start + static_cast<double>(i) * dv_step;
        Handle(Geom2d_Line) line2d = new Geom2d_Line(gp_Pnt2d(u0, v0), dir2d);
        Handle(Geom2d_TrimmedCurve) seg2d = new Geom2d_TrimmedCurve(line2d, 0.0, seg_len_2d);
        TopoDS_Edge edge = BRepBuilderAPI_MakeEdge(seg2d, cyl);
        BRepLib::BuildCurves3d(edge);
        mk_wire.Add(edge);
    }
    if (!mk_wire.IsDone()) {
        throw std::runtime_error("E_OPERATION_FAILED|OCCT helix spine MakeWire failed");
    }
    return mk_wire.Wire();
}

static TopoDS_Shape sweep_helical_cutter(
    const TopoDS_Wire& spine_wire,
    const TopoDS_Wire& profile_wire,
    const gp_Dir& axis_dir,
    int max_segments) {
    BRepOffsetAPI_MakePipeShell pipe(spine_wire);
    pipe.SetMode(axis_dir);
    pipe.SetTransitionMode(BRepBuilderAPI_Transformed);
    pipe.SetTolerance(1e-3, 1e-3, 2e-2);
    pipe.SetMaxDegree(3);
    pipe.SetMaxSegments(std::max(64, max_segments));
    pipe.SetForceApproxC1(true);
    pipe.Add(profile_wire, false, false);
    if (!pipe.IsReady()) {
        throw std::runtime_error("E_OPERATION_FAILED|OCCT helical MakePipeShell not ready");
    }
    pipe.Build();
    if (!pipe.IsDone()) {
        throw std::runtime_error("E_OPERATION_FAILED|OCCT helical MakePipeShell failed");
    }
    if (!pipe.MakeSolid()) {
        throw std::runtime_error("E_OPERATION_FAILED|OCCT helical MakePipeShell failed to build closed solid");
    }
    TopoDS_Shape cutter = pipe.Shape();
    GProp_GProps cprops;
    BRepGProp::VolumeProperties(cutter, cprops);
    if (cprops.Mass() < 0.0) {
        cutter.Reverse();
    }
    return cutter;
}

std::unique_ptr<ShapeHandle> apply_helical_thread(
    const ShapeHandle& shape,
    double ox, double oy, double oz,
    double ax, double ay, double az,
    double nominal_dia_mm,
    double pitch_mm,
    double length_mm,
    bool is_internal,
    bool left_hand) {
    OcctScopedLock lock(g_occt_kernel_mutex, "HelicalThread");
    if (shape.shape.IsNull()) {
        throw std::runtime_error("E_NULL_SHAPE|HelicalThread: Quellgeometrie ist leer");
    }
    if (!is_valid_coord(ox) || !is_valid_coord(oy) || !is_valid_coord(oz) ||
        !is_valid_dir(ax, ay, az)) {
        throw std::runtime_error("E_INVALID_INPUT|HelicalThread axis origin or direction is invalid");
    }
    if (!std::isfinite(nominal_dia_mm) || nominal_dia_mm < 1.5 || nominal_dia_mm > MAX_CAD_DIM) {
        throw std::runtime_error("E_INVALID_INPUT|HelicalThread nominal diameter must be >= 1.5 mm");
    }
    if (!std::isfinite(pitch_mm) || pitch_mm < 0.25 || pitch_mm >= nominal_dia_mm * 0.45) {
        throw std::runtime_error("E_INVALID_INPUT|HelicalThread pitch must be >= 0.25 mm and < 0.45 * nominal_dia");
    }
    if (!std::isfinite(length_mm) || length_mm < pitch_mm * 0.5 || length_mm > 500.0) {
        throw std::runtime_error("E_INVALID_INPUT|HelicalThread length must be >= 0.5 * pitch and <= 500 mm");
    }

    try {
        gp_Pnt origin(ox, oy, oz);
        gp_Dir z_dir(ax, ay, az);
        gp_Vec x_vec, y_vec;
        build_axis_frame(z_dir, x_vec, y_vec);
        gp_Vec z_vec(z_dir);

        // Cap modeled turns safely at 80 turns so OCCT stays fast and numerically robust
        constexpr double kMaxTurns = 80.0;
        double modeled_length = std::min(length_mm, kMaxTurns * pitch_mm);
        double v_start = -0.5 * pitch_mm;
        double v_end = modeled_length + 0.5 * pitch_mm;
        double total_turns = (v_end - v_start) / pitch_mm;
        double u_sign = left_hand ? -1.0 : 1.0;
        double du_total = u_sign * 2.0 * M_PI * total_turns;

        double r_maj = nominal_dia_mm * 0.5;
        double r_ref = is_internal ? ((nominal_dia_mm - pitch_mm) * 0.5) : r_maj;

        TopoDS_Wire spine_wire = build_helix_wire(
            origin, z_dir, x_vec, r_ref, v_start, v_end, du_total, M_PI);

        // ISO 68-1 / DIN 13 60-degree trapezoidal cutter tooth profile in the axial-radial plane
        constexpr double kTan30 = 0.5773502691896257645;
        double h3 = 0.6134 * pitch_mm;
        double over_radial = 0.15 * pitch_mm;

        auto make_rz_pnt = [&](double r, double z_off) -> gp_Pnt {
            double v = v_start + z_off;
            return gp_Pnt(
                origin.X() + r * x_vec.X() + v * z_vec.X(),
                origin.Y() + r * x_vec.Y() + v * z_vec.Y(),
                origin.Z() + r * x_vec.Z() + v * z_vec.Z());
        };

        BRepBuilderAPI_MakePolygon poly;
        if (!is_internal) {
            double r_min = r_maj - h3;
            double over_flank = 0.03 * pitch_mm;
            double r_mid = r_maj + over_flank;
            double r_out = r_maj + over_radial;
            double w_root = pitch_mm / 12.0;
            double w_mid = w_root + (h3 + over_flank) * kTan30;

            poly.Add(make_rz_pnt(r_min, -w_root));
            poly.Add(make_rz_pnt(r_mid, -w_mid));
            poly.Add(make_rz_pnt(r_out, -w_mid));
            poly.Add(make_rz_pnt(r_out, +w_mid));
            poly.Add(make_rz_pnt(r_mid, +w_mid));
            poly.Add(make_rz_pnt(r_min, +w_root));
        } else {
            double w_tip = pitch_mm / 16.0;
            double r_mid = std::max(0.2 * r_maj, r_maj - h3 - 0.06 * pitch_mm);
            double w_mid = std::min(0.46 * pitch_mm, w_tip + (r_maj - r_mid) * kTan30);
            double r_in = std::max(0.1 * r_maj, r_maj - h3 - over_radial);

            if (r_in < r_mid - 1e-3) {
                poly.Add(make_rz_pnt(r_in, -w_mid));
                poly.Add(make_rz_pnt(r_mid, -w_mid));
                poly.Add(make_rz_pnt(r_maj, -w_tip));
                poly.Add(make_rz_pnt(r_maj, +w_tip));
                poly.Add(make_rz_pnt(r_mid, +w_mid));
                poly.Add(make_rz_pnt(r_in, +w_mid));
            } else {
                poly.Add(make_rz_pnt(r_mid, -w_mid));
                poly.Add(make_rz_pnt(r_maj, -w_tip));
                poly.Add(make_rz_pnt(r_maj, +w_tip));
                poly.Add(make_rz_pnt(r_mid, +w_mid));
            }
        }
        poly.Close();
        if (!poly.IsDone()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT thread profile polygon failed");
        }

        TopoDS_Shape cutter = sweep_helical_cutter(
            spine_wire,
            poly.Wire(),
            z_dir,
            static_cast<int>(std::ceil(total_turns * 16.0)));

        const GeometryTolerancePolicyCpp thr_pol =
            compute_geometry_tolerance_policy(shape.shape, &cutter, nullptr);
        const double thr_fuzzy = std::min(1e-4, thr_pol.max_allowed_fuzzy_mm);
        TopoDS_Shape cut_shape;
        if (!run_single_boolean_nondestructive<BRepAlgoAPI_Cut>(
                shape.shape, cutter, thr_fuzzy, cut_shape)) {
            throw std::runtime_error("E_BOOLEAN_FAILED|HelicalThread boolean cut failed");
        }
        return finalize_solid(cut_shape, "HelicalThread");
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(std::string("E_OPERATION_FAILED|OCCT HelicalThread error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in apply_helical_thread");
    }
}

static TopoDS_Shape make_knurl_groove_cutter(
    const gp_Pnt& origin,
    const gp_Dir& z_dir,
    const gp_Vec& x_vec,
    const gp_Vec& y_vec,
    double radius,
    double length_mm,
    double depth_mm,
    double max_circ_half_w,
    double helix_angle_deg) {
    gp_Vec z_vec(z_dir);
    double r_root = radius - depth_mm;
    double angle_rad = helix_angle_deg * M_PI / 180.0;
    double cos_a = std::max(0.5, std::cos(angle_rad));

    // Compute clean 3-vertex triangular V-groove profile (2 flanks + 1 outer back face)
    // with radial overhang outside `radius` so boolean cut has zero coplanar slivers.
    double over_radial = std::max(0.15, 0.2 * depth_mm);
    double r_out = radius + over_radial;
    double w_out_ideal = (depth_mm + over_radial) / cos_a;
    double w_out = std::min(max_circ_half_w, w_out_ideal);

    auto make_xy_pnt = [&](double r, double y_off) -> gp_Pnt {
        return gp_Pnt(
            origin.X() + r * x_vec.X() + y_off * y_vec.X(),
            origin.Y() + r * x_vec.Y() + y_off * y_vec.Y(),
            origin.Z() + r * x_vec.Z() + y_off * y_vec.Z());
    };

    BRepBuilderAPI_MakePolygon poly;
    poly.Add(make_xy_pnt(r_root, 0.0));
    poly.Add(make_xy_pnt(r_out, +w_out));
    poly.Add(make_xy_pnt(r_out, -w_out));
    poly.Close();
    if (!poly.IsDone()) {
        throw std::runtime_error("E_OPERATION_FAILED|OCCT knurl groove profile failed");
    }

    if (std::abs(helix_angle_deg) < 1e-6) {
        BRepBuilderAPI_MakeFace mk_face(poly.Wire(), true);
        if (!mk_face.IsDone()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT knurl straight face failed");
        }
        BRepPrimAPI_MakePrism prism(mk_face.Face(), z_vec * length_mm, true);
        prism.Build();
        if (!prism.IsDone()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT knurl straight prism failed");
        }
        TopoDS_Shape cutter = prism.Shape();
        GProp_GProps cprops;
        BRepGProp::VolumeProperties(cutter, cprops);
        if (cprops.Mass() < 0.0) {
            cutter.Reverse();
        }
        return cutter;
    }

    double du_total = std::tan(angle_rad) * (length_mm / radius);
    double turns = std::abs(du_total) / (2.0 * M_PI);
    constexpr double kMaxKnurlHelixTurns = 200.0;
    if (!std::isfinite(turns) || turns > kMaxKnurlHelixTurns) {
        throw std::runtime_error(
            "E_INVALID_INPUT|Knurl helix turns exceed safe maximum (<= 200 turns)");
    }
    TopoDS_Wire spine_wire = build_helix_wire(
        origin, z_dir, x_vec, radius, 0.0, length_mm, du_total, 2.0 * M_PI);

    int segs = std::max(32, static_cast<int>(std::ceil(turns * 16.0)));
    return sweep_helical_cutter(spine_wire, poly.Wire(), z_dir, segs);
}

static TopoDS_Shape cut_knurl_pass(
    const TopoDS_Shape& base_shape,
    const TopoDS_Shape& single_cutter,
    const gp_Ax1& axis,
    int n_teeth) {
    BRep_Builder builder;
    TopoDS_Compound comp;
    builder.MakeCompound(comp);
    double step_rad = (2.0 * M_PI) / static_cast<double>(n_teeth);
    for (int i = 0; i < n_teeth; ++i) {
        if (i == 0) {
            builder.Add(comp, single_cutter);
        } else {
            gp_Trsf rot;
            rot.SetRotation(axis, step_rad * static_cast<double>(i));
            BRepBuilderAPI_Transform xf(single_cutter, rot, true);
            if (!xf.IsDone() || xf.Shape().IsNull()) {
                throw std::runtime_error("E_OPERATION_FAILED|Knurl circular pattern transform failed");
            }
            builder.Add(comp, xf.Shape());
        }
    }

    const GeometryTolerancePolicyCpp kn_pol =
        compute_geometry_tolerance_policy(base_shape, &comp, nullptr);
    const double kn_fuzzy = std::min(1e-4, kn_pol.max_allowed_fuzzy_mm);
    TopoDS_Shape cut_shape;
    if (!run_single_boolean_nondestructive<BRepAlgoAPI_Cut>(
            base_shape, comp, kn_fuzzy, cut_shape)) {
        throw std::runtime_error("E_BOOLEAN_FAILED|Knurl boolean cut failed");
    }
    return cut_shape;
}

std::unique_ptr<ShapeHandle> apply_knurl(
    const ShapeHandle& shape,
    double ox, double oy, double oz,
    double ax, double ay, double az,
    double diameter_mm,
    double length_mm,
    double pitch_mm,
    double depth_mm,
    uint8_t pattern_code) {
    OcctScopedLock lock(g_occt_kernel_mutex, "Knurl");
    if (shape.shape.IsNull()) {
        throw std::runtime_error("E_NULL_SHAPE|Knurl: Quellgeometrie ist leer");
    }
    if (!is_valid_coord(ox) || !is_valid_coord(oy) || !is_valid_coord(oz) ||
        !is_valid_dir(ax, ay, az)) {
        throw std::runtime_error("E_INVALID_INPUT|Knurl axis origin or direction is invalid");
    }
    if (!std::isfinite(diameter_mm) || diameter_mm < 3.0 || diameter_mm > MAX_CAD_DIM) {
        throw std::runtime_error("E_INVALID_INPUT|Knurl diameter must be >= 3.0 mm");
    }
    if (!std::isfinite(length_mm) || length_mm < 1.0 || length_mm > MAX_CAD_DIM) {
        throw std::runtime_error("E_INVALID_INPUT|Knurl length must be >= 1.0 mm");
    }
    if (!std::isfinite(pitch_mm) || pitch_mm < 0.3 || pitch_mm > MAX_CAD_DIM) {
        throw std::runtime_error("E_INVALID_INPUT|Knurl pitch must be >= 0.3 mm");
    }
    if (!std::isfinite(depth_mm) || depth_mm <= 0.05 || depth_mm >= diameter_mm * 0.2) {
        throw std::runtime_error("E_INVALID_INPUT|Knurl depth must be > 0.05 mm and < 0.2 * diameter");
    }
    if (pattern_code > 3) {
        throw std::runtime_error("E_INVALID_INPUT|Knurl pattern_code must be 0..=3");
    }
    if (pattern_code != 0) {
        // Guard helical knurl turns (<= 200 turns) to prevent unbounded helix/sweep DoS.
        constexpr double kMaxKnurlHelixTurns = 200.0;
        const double radius = diameter_mm * 0.5;
        const double max_len = (pattern_code == 1) ? (length_mm + 0.01) : length_mm;
        const double turns =
            std::abs(std::tan(30.0 * M_PI / 180.0) * (max_len / radius)) / (2.0 * M_PI);
        if (!std::isfinite(turns) || turns > kMaxKnurlHelixTurns) {
            throw std::runtime_error(
                "E_INVALID_INPUT|Knurl helix turns exceed safe maximum (<= 200 turns)");
        }
    }

    try {
        gp_Pnt origin(ox, oy, oz);
        gp_Dir z_dir(ax, ay, az);
        gp_Vec x_vec, y_vec;
        build_axis_frame(z_dir, x_vec, y_vec);
        gp_Ax1 axis(origin, z_dir);

        double radius = diameter_mm * 0.5;
        int n_teeth = std::clamp(
            static_cast<int>(std::llround((M_PI * diameter_mm) / pitch_mm)),
            8,
            48);
        if (pattern_code == 1) {
            // DiamondRGE performs two crossing helical boolean passes (O(N^2) diamond facets);
            // capping at 20 teeth keeps the diamond pattern visually authentic and responsive.
            n_teeth = std::min(n_teeth, 20);
        }
        // Keep N patterned cutters strictly disjoint at the cylinder circumference
        double chord_spacing = 2.0 * radius * std::sin(M_PI / static_cast<double>(n_teeth));
        double max_circ_half_w = 0.45 * chord_spacing;

        TopoDS_Shape result = shape.shape;
        if (pattern_code == 0) {
            // StraightRAA (parallel axial grooves)
            TopoDS_Shape cutter = make_knurl_groove_cutter(
                origin, z_dir, x_vec, y_vec, radius, length_mm, depth_mm, max_circ_half_w, 0.0);
            result = cut_knurl_pass(result, cutter, axis, n_teeth);
        } else if (pattern_code == 1) {
            // DiamondRGE (+30 deg then -30 deg).
            // Offset the second pass root depth and axial ends by 5 microns so crossing V-roots
            // and end caps intersect cleanly without degenerate tangent coincidences in BOPAlgo.
            TopoDS_Shape cutter_pos = make_knurl_groove_cutter(
                origin, z_dir, x_vec, y_vec, radius, length_mm, depth_mm, max_circ_half_w, +30.0);
            result = cut_knurl_pass(result, cutter_pos, axis, n_teeth);

            gp_Vec z_vec(z_dir);
            gp_Pnt origin_neg(
                origin.X() - z_vec.X() * 0.005,
                origin.Y() - z_vec.Y() * 0.005,
                origin.Z() - z_vec.Z() * 0.005);
            TopoDS_Shape cutter_neg = make_knurl_groove_cutter(
                origin_neg,
                z_dir,
                x_vec,
                y_vec,
                radius,
                length_mm + 0.01,
                depth_mm + 0.005,
                max_circ_half_w,
                -30.0);
            result = cut_knurl_pass(result, cutter_neg, axis, n_teeth);
        } else if (pattern_code == 2) {
            // LeftRBL (-30 deg)
            TopoDS_Shape cutter = make_knurl_groove_cutter(
                origin, z_dir, x_vec, y_vec, radius, length_mm, depth_mm, max_circ_half_w, -30.0);
            result = cut_knurl_pass(result, cutter, axis, n_teeth);
        } else {
            // RightRBR (+30 deg)
            TopoDS_Shape cutter = make_knurl_groove_cutter(
                origin, z_dir, x_vec, y_vec, radius, length_mm, depth_mm, max_circ_half_w, +30.0);
            result = cut_knurl_pass(result, cutter, axis, n_teeth);
        }

        return finalize_solid(result, "Knurl");
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(std::string("E_OPERATION_FAILED|OCCT Knurl error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in apply_knurl");
    }
}

std::unique_ptr<ShapeHandle> apply_revolved_groove(
    const ShapeHandle& shape,
    double ox, double oy, double oz,
    double ax, double ay, double az,
    double base_dia_mm,
    double width_mm,
    double depth_mm,
    bool is_internal) {
    OcctScopedLock lock(g_occt_kernel_mutex, "RevolvedGroove");
    if (shape.shape.IsNull()) {
        throw std::runtime_error("E_NULL_SHAPE|RevolvedGroove: Quellgeometrie ist leer");
    }
    if (!is_valid_coord(ox) || !is_valid_coord(oy) || !is_valid_coord(oz) ||
        !is_valid_dir(ax, ay, az)) {
        throw std::runtime_error("E_INVALID_INPUT|RevolvedGroove axis origin or direction is invalid");
    }
    if (!std::isfinite(base_dia_mm) || base_dia_mm < 1.0 || base_dia_mm > MAX_CAD_DIM) {
        throw std::runtime_error("E_INVALID_INPUT|RevolvedGroove base diameter must be >= 1.0 mm");
    }
    if (!std::isfinite(width_mm) || width_mm < 0.1 || width_mm > MAX_CAD_DIM) {
        throw std::runtime_error("E_INVALID_INPUT|RevolvedGroove width must be >= 0.1 mm");
    }
    if (!std::isfinite(depth_mm) || depth_mm < 0.05 || depth_mm > MAX_CAD_DIM) {
        throw std::runtime_error("E_INVALID_INPUT|RevolvedGroove depth must be >= 0.05 mm");
    }
    if (!is_internal && depth_mm >= base_dia_mm * 0.49) {
        throw std::runtime_error("E_INVALID_INPUT|External RevolvedGroove depth must be < 0.49 * base_dia");
    }

    try {
        gp_Pnt origin(ox, oy, oz);
        gp_Dir z_dir(ax, ay, az);
        gp_Vec x_vec, y_vec;
        build_axis_frame(z_dir, x_vec, y_vec);
        gp_Vec z_vec(z_dir);

        double r_base = base_dia_mm * 0.5;
        double over = is_internal ? std::min(0.2, r_base * 0.5) : 0.2;
        double r_min = is_internal ? (r_base - over) : (r_base - depth_mm);
        double r_max = is_internal ? (r_base + depth_mm) : (r_base + over);
        double half_w = 0.5 * width_mm;

        auto make_rz_pnt = [&](double r, double z_off) -> gp_Pnt {
            return gp_Pnt(
                origin.X() + r * x_vec.X() + z_off * z_vec.X(),
                origin.Y() + r * x_vec.Y() + z_off * z_vec.Y(),
                origin.Z() + r * x_vec.Z() + z_off * z_vec.Z());
        };

        BRepBuilderAPI_MakePolygon poly;
        poly.Add(make_rz_pnt(r_min, -half_w));
        poly.Add(make_rz_pnt(r_max, -half_w));
        poly.Add(make_rz_pnt(r_max, +half_w));
        poly.Add(make_rz_pnt(r_min, +half_w));
        poly.Close();
        if (!poly.IsDone()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT RevolvedGroove polygon failed");
        }

        BRepBuilderAPI_MakeFace mk_face(poly.Wire(), true);
        if (!mk_face.IsDone()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT RevolvedGroove face failed");
        }

        gp_Ax1 axis(origin, z_dir);
        BRepPrimAPI_MakeRevol revol(mk_face.Face(), axis, 2.0 * M_PI, true);
        revol.Build();
        if (!revol.IsDone()) {
            throw std::runtime_error("E_OPERATION_FAILED|OCCT RevolvedGroove MakeRevol failed");
        }

        TopoDS_Shape ring_cutter = revol.Shape();
        GProp_GProps cprops;
        BRepGProp::VolumeProperties(ring_cutter, cprops);
        if (cprops.Mass() < 0.0) {
            ring_cutter.Reverse();
        }

        const GeometryTolerancePolicyCpp grv_pol =
            compute_geometry_tolerance_policy(shape.shape, &ring_cutter, nullptr);
        const double grv_fuzzy = std::min(1e-4, grv_pol.max_allowed_fuzzy_mm);
        TopoDS_Shape cut_shape;
        if (!run_single_boolean_nondestructive<BRepAlgoAPI_Cut>(
                shape.shape, ring_cutter, grv_fuzzy, cut_shape)) {
            throw std::runtime_error("E_BOOLEAN_FAILED|RevolvedGroove boolean cut failed");
        }
        return finalize_solid(cut_shape, "RevolvedGroove");
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(std::string("E_OPERATION_FAILED|OCCT RevolvedGroove error: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unknown C++ exception in apply_revolved_groove");
    }
}

static rust::Vec<ProjectedCurveFfi> project_edge_list_to_plane(
    const std::vector<TopoDS_Edge>& edges,
    double ox, double oy, double oz,
    double ux, double uy, double uz,
    double vx, double vy, double vz,
    double nx, double ny, double nz) {
    rust::Vec<ProjectedCurveFfi> out;
    gp_Vec u_vec, v_vec, n_vec;
    if (edges.empty() ||
        !is_valid_coord(ox) || !is_valid_coord(oy) || !is_valid_coord(oz) ||
        !normalize_plane_frame(ux, uy, uz, vx, vy, vz, nx, ny, nz, u_vec, v_vec, n_vec)) {
        return out;
    }

    gp_Pnt origin(ox, oy, oz);
    gp_Dir n_dir(n_vec);

    auto proj2d = [&](const gp_Pnt& p) -> std::pair<double, double> {
        gp_Vec d(origin, p);
        return {d.Dot(u_vec), d.Dot(v_vec)};
    };

    constexpr double kMinLen = 1e-4;
    constexpr double kDedupTol = 1e-3;

    auto pt_close = [&](double ax, double ay, double bx, double by) -> bool {
        return std::hypot(ax - bx, ay - by) < kDedupTol;
    };

    auto push_unique = [&](const ProjectedCurveFfi& cand) {
        for (const auto& ex : out) {
            if (ex.kind != cand.kind) {
                continue;
            }
            if (cand.kind == 0) {
                bool same_dir = pt_close(ex.x0, ex.y0, cand.x0, cand.y0) &&
                                pt_close(ex.x1, ex.y1, cand.x1, cand.y1);
                bool rev_dir = pt_close(ex.x0, ex.y0, cand.x1, cand.y1) &&
                               pt_close(ex.x1, ex.y1, cand.x0, cand.y0);
                if (same_dir || rev_dir) {
                    return;
                }
            } else if (cand.kind == 1) {
                if (pt_close(ex.x0, ex.y0, cand.x0, cand.y0) &&
                    std::abs(ex.x1 - cand.x1) < kDedupTol) {
                    return;
                }
            } else if (cand.kind == 2) {
                bool mid_ok = pt_close(ex.xm, ex.ym, cand.xm, cand.ym);
                bool same_dir = pt_close(ex.x0, ex.y0, cand.x0, cand.y0) &&
                                pt_close(ex.x1, ex.y1, cand.x1, cand.y1);
                bool rev_dir = pt_close(ex.x0, ex.y0, cand.x1, cand.y1) &&
                               pt_close(ex.x1, ex.y1, cand.x0, cand.y0);
                if (mid_ok && (same_dir || rev_dir)) {
                    return;
                }
            }
        }
        out.push_back(cand);
    };

    auto emit_discretized = [&](BRepAdaptor_Curve& curve, double u0, double u1, double defl) {
        GCPnts_UniformDeflection disc(curve, defl, true);
        if (disc.IsDone() && disc.NbPoints() >= 2) {
            int np = disc.NbPoints();
            for (int k = 1; k < np; ++k) {
                auto [x0, y0] = proj2d(disc.Value(k));
                auto [x1, y1] = proj2d(disc.Value(k + 1));
                double len = std::hypot(x1 - x0, y1 - y0);
                if (std::isfinite(len) && len >= kMinLen) {
                    ProjectedCurveFfi seg{};
                    seg.kind = 0;
                    seg.x0 = x0;
                    seg.y0 = y0;
                    seg.x1 = x1;
                    seg.y1 = y1;
                    push_unique(seg);
                }
            }
            return;
        }
        // Fallback uniform parameter sampling if GCPnts_UniformDeflection fails
        constexpr int kSteps = 24;
        for (int k = 0; k < kSteps; ++k) {
            double ta = u0 + (u1 - u0) * (static_cast<double>(k) / static_cast<double>(kSteps));
            double tb = u0 + (u1 - u0) * (static_cast<double>(k + 1) / static_cast<double>(kSteps));
            auto [x0, y0] = proj2d(curve.Value(ta));
            auto [x1, y1] = proj2d(curve.Value(tb));
            double len = std::hypot(x1 - x0, y1 - y0);
            if (std::isfinite(len) && len >= kMinLen) {
                ProjectedCurveFfi seg{};
                seg.kind = 0;
                seg.x0 = x0;
                seg.y0 = y0;
                seg.x1 = x1;
                seg.y1 = y1;
                push_unique(seg);
            }
        }
    };

    for (const TopoDS_Edge& edge : edges) {
        try {
            if (edge.IsNull() || BRep_Tool::Degenerated(edge)) {
                continue;
            }
            TopLoc_Location edge_loc;
            Standard_Real c_first = 0.0, c_last = 0.0;
            Handle(Geom_Curve) geom_curve = BRep_Tool::Curve(edge, edge_loc, c_first, c_last);
            if (geom_curve.IsNull()) {
                continue;
            }
            BRepAdaptor_Curve curve(edge);
            double u0 = curve.FirstParameter();
            double u1 = curve.LastParameter();
            if (!std::isfinite(u0) || !std::isfinite(u1) || std::abs(u1 - u0) < 1e-9) {
                continue;
            }

            GeomAbs_CurveType ctype = curve.GetType();
            if (ctype == GeomAbs_Line) {
                auto [x0, y0] = proj2d(curve.Value(u0));
                auto [x1, y1] = proj2d(curve.Value(u1));
                double len = std::hypot(x1 - x0, y1 - y0);
                if (std::isfinite(len) && len >= kMinLen) {
                    ProjectedCurveFfi seg{};
                    seg.kind = 0;
                    seg.x0 = x0;
                    seg.y0 = y0;
                    seg.x1 = x1;
                    seg.y1 = y1;
                    push_unique(seg);
                }
            } else if (ctype == GeomAbs_Circle) {
                gp_Circ circ = curve.Circle();
                double radius = circ.Radius();
                gp_Dir cnorm = circ.Axis().Direction();
                if (std::isfinite(radius) && radius >= kMinLen &&
                    std::abs(cnorm.Dot(n_dir)) > 0.999999) {
                    if (std::abs(u1 - u0) > 2.0 * M_PI - 1e-3) {
                        auto [cx, cy] = proj2d(circ.Location());
                        if (std::isfinite(cx) && std::isfinite(cy)) {
                            ProjectedCurveFfi c{};
                            c.kind = 1;
                            c.x0 = cx;
                            c.y0 = cy;
                            c.x1 = radius;
                            push_unique(c);
                        }
                    } else {
                        auto [x0, y0] = proj2d(curve.Value(u0));
                        auto [xm, ym] = proj2d(curve.Value(0.5 * (u0 + u1)));
                        auto [x1, y1] = proj2d(curve.Value(u1));
                        double d0m = std::hypot(xm - x0, ym - y0);
                        double dm1 = std::hypot(x1 - xm, y1 - ym);
                        if (std::isfinite(d0m) && std::isfinite(dm1) &&
                            d0m >= kMinLen && dm1 >= kMinLen) {
                            ProjectedCurveFfi arc{};
                            arc.kind = 2;
                            arc.x0 = x0;
                            arc.y0 = y0;
                            arc.xm = xm;
                            arc.ym = ym;
                            arc.x1 = x1;
                            arc.y1 = y1;
                            push_unique(arc);
                        }
                    }
                } else {
                    double defl = std::clamp(radius * 0.01, 0.01, 0.05);
                    emit_discretized(curve, u0, u1, defl);
                }
            } else {
                emit_discretized(curve, u0, u1, 0.05);
            }
        } catch (const Standard_Failure&) {
            continue;
        }
    }

    return out;
}

rust::Vec<ProjectedCurveFfi> project_face_boundary_2d(
    const ShapeHandle& shape,
    uint32_t face_id,
    double ox, double oy, double oz,
    double ux, double uy, double uz,
    double vx, double vy, double vz,
    double nx, double ny, double nz) {
    try {
        OcctScopedLock lock(g_occt_kernel_mutex);
        if (shape.shape.IsNull() || face_id == 0) {
            return rust::Vec<ProjectedCurveFfi>();
        }
        TopTools_IndexedMapOfShape face_map;
        TopExp::MapShapes(shape.shape, TopAbs_FACE, face_map);
        if (!valid_map_id(face_id, face_map)) {
            return rust::Vec<ProjectedCurveFfi>();
        }
        const TopoDS_Face& face = TopoDS::Face(face_map(static_cast<int>(face_id)));
        TopTools_IndexedMapOfShape face_edges;
        TopExp::MapShapes(face, TopAbs_EDGE, face_edges);

        std::vector<TopoDS_Edge> edges;
        edges.reserve(static_cast<size_t>(face_edges.Extent()));
        for (int i = 1; i <= face_edges.Extent(); ++i) {
            edges.push_back(TopoDS::Edge(face_edges(i)));
        }
        return project_edge_list_to_plane(
            edges, ox, oy, oz, ux, uy, uz, vx, vy, vz, nx, ny, nz);
    } catch (const Standard_Failure&) {
        return rust::Vec<ProjectedCurveFfi>();
    } catch (...) {
        return rust::Vec<ProjectedCurveFfi>();
    }
}

rust::Vec<ProjectedCurveFfi> project_edges_to_plane_2d(
    const ShapeHandle& shape,
    rust::Slice<const uint32_t> edge_ids,
    double ox, double oy, double oz,
    double ux, double uy, double uz,
    double vx, double vy, double vz,
    double nx, double ny, double nz) {
    try {
        OcctScopedLock lock(g_occt_kernel_mutex);
        if (shape.shape.IsNull() || edge_ids.empty()) {
            return rust::Vec<ProjectedCurveFfi>();
        }
        TopTools_IndexedMapOfShape edge_map;
        TopExp::MapShapes(shape.shape, TopAbs_EDGE, edge_map);
        if (edge_map.IsEmpty()) {
            return rust::Vec<ProjectedCurveFfi>();
        }

        std::vector<TopoDS_Edge> edges;
        edges.reserve(edge_ids.size());
        const uint32_t n_edges = safe_map_extent(edge_map);
        for (uint32_t eid : edge_ids) {
            if (eid >= 1 && eid <= n_edges) {
                edges.push_back(TopoDS::Edge(edge_map(static_cast<int>(eid))));
            }
        }
        return project_edge_list_to_plane(
            edges, ox, oy, oz, ux, uy, uz, vx, vy, vz, nx, ny, nz);
    } catch (const Standard_Failure&) {
        return rust::Vec<ProjectedCurveFfi>();
    } catch (...) {
        return rust::Vec<ProjectedCurveFfi>();
    }
}

GeometryAuditFfiResult validate_geometry_report(const ShapeHandle& shape) {
    try {
        OcctScopedLock lock(g_occt_kernel_mutex);
        GeometryAuditFfiResult out{};
        out.is_valid = false;
        out.min_edge_length_mm = 0.0;
        out.min_face_area_mm2 = 0.0;
        out.volume_mm3 = 0.0;
        out.surface_area_mm2 = 0.0;

        if (shape.shape.IsNull()) {
            out.issues.push_back(rust::String("Shape is null"));
            return out;
        }

        try {
        BRepCheck_Analyzer analyzer(shape.shape, Standard_True);
        bool brep_ok = (analyzer.IsValid() == Standard_True);
        if (!brep_ok) {
            out.issues.push_back(rust::String("BRepCheck_Analyzer detected invalid B-Rep topology or geometry"));
        }

        TopTools_IndexedMapOfShape solids, shells, faces, edges, vertices;
        TopExp::MapShapes(shape.shape, TopAbs_SOLID, solids);
        TopExp::MapShapes(shape.shape, TopAbs_SHELL, shells);
        TopExp::MapShapes(shape.shape, TopAbs_FACE, faces);
        TopExp::MapShapes(shape.shape, TopAbs_EDGE, edges);
        TopExp::MapShapes(shape.shape, TopAbs_VERTEX, vertices);

        out.solid_count = static_cast<uint32_t>(solids.Extent());
        out.shell_count = static_cast<uint32_t>(shells.Extent());
        out.face_count = static_cast<uint32_t>(faces.Extent());
        out.edge_count = static_cast<uint32_t>(edges.Extent());
        out.vertex_count = static_cast<uint32_t>(vertices.Extent());

        uint32_t open_shells = 0;
        for (int i = 1; i <= shells.Extent(); ++i) {
            if (!BRep_Tool::IsClosed(shells(i))) {
                open_shells++;
            }
        }
        out.open_shell_count = open_shells;

        if (out.solid_count == 0) {
            out.issues.push_back(rust::String("No closed solid body found (solid_count == 0)"));
        }
        if (open_shells > 0) {
            out.issues.push_back(rust::String(
                "Open shell(s) detected: " + std::to_string(open_shells) + " shell(s) are not watertight"));
        }

        constexpr double kSliverAreaThreshold = 0.05;
        constexpr double kShortEdgeThreshold = 0.05;

        bool has_face_area = false;
        double min_face_area = 0.0;
        for (int f_idx = 1; f_idx <= faces.Extent(); ++f_idx) {
            const TopoDS_Face& face = TopoDS::Face(faces(f_idx));
            GProp_GProps fprops;
            BRepGProp::SurfaceProperties(face, fprops);
            double area = std::isfinite(fprops.Mass()) ? std::abs(fprops.Mass()) : 0.0;
            if (!has_face_area || area < min_face_area) {
                min_face_area = area;
                has_face_area = true;
            }
            if (area < kSliverAreaThreshold) {
                out.sliver_face_ids.push_back(static_cast<uint32_t>(f_idx));
            }
        }
        out.min_face_area_mm2 = has_face_area ? min_face_area : 0.0;

        bool has_edge_len = false;
        double min_edge_len = 0.0;
        for (int e_idx = 1; e_idx <= edges.Extent(); ++e_idx) {
            const TopoDS_Edge& edge = TopoDS::Edge(edges(e_idx));
            if (BRep_Tool::Degenerated(edge)) {
                continue;
            }
            GProp_GProps lprops;
            BRepGProp::LinearProperties(edge, lprops);
            double len = std::isfinite(lprops.Mass()) ? std::abs(lprops.Mass()) : 0.0;
            if (!has_edge_len || len < min_edge_len) {
                min_edge_len = len;
                has_edge_len = true;
            }
            if (len < kShortEdgeThreshold) {
                out.short_edge_ids.push_back(static_cast<uint32_t>(e_idx));
            }
        }
        out.min_edge_length_mm = has_edge_len ? min_edge_len : 0.0;

        if (!out.sliver_face_ids.empty()) {
            out.issues.push_back(rust::String(
                "Sliver face(s) (< 0.05 mm^2) detected: " + std::to_string(out.sliver_face_ids.size())));
        }
        if (!out.short_edge_ids.empty()) {
            out.issues.push_back(rust::String(
                "Short edge(s) (< 0.05 mm) detected: " + std::to_string(out.short_edge_ids.size())));
        }

        Bnd_Box v_bbox;
        BRepBndLib::AddOptimal(shape.shape, v_bbox, Standard_False, Standard_False);
        if (v_bbox.IsVoid()) {
            BRepBndLib::Add(shape.shape, v_bbox);
        }
        gp_Pnt v_ref_pt(0.0, 0.0, 0.0);
        if (!v_bbox.IsVoid()) {
            double bx0 = 0.0, by0 = 0.0, bz0 = 0.0, bx1 = 0.0, by1 = 0.0, bz1 = 0.0;
            v_bbox.Get(bx0, by0, bz0, bx1, by1, bz1);
            const double cx = 0.5 * (bx0 + bx1);
            const double cy = 0.5 * (by0 + by1);
            const double cz = 0.5 * (bz0 + bz1);
            if (std::isfinite(cx) && std::isfinite(cy) && std::isfinite(cz)) {
                v_ref_pt = gp_Pnt(cx, cy, cz);
            }
        }
        GProp_GProps vprops;
        compute_volume_props_accurate(shape.shape, vprops, v_ref_pt, false, false);
        bool volume_positive = std::isfinite(vprops.Mass()) && vprops.Mass() > 1e-6;
        out.volume_mm3 = std::isfinite(vprops.Mass()) ? std::abs(vprops.Mass()) : 0.0;
        if (!volume_positive) {
            out.issues.push_back(rust::String("Solid volume is zero or negative"));
        }

        GProp_GProps sprops;
        BRepGProp::SurfaceProperties(shape.shape, sprops);
        out.surface_area_mm2 = std::isfinite(sprops.Mass()) ? std::abs(sprops.Mass()) : 0.0;

        out.is_valid = brep_ok && (out.solid_count > 0) && (open_shells == 0) && volume_positive;
        return out;
        } catch (const Standard_Failure& ex) {
            out.is_valid = false;
            try {
                out.issues.push_back(rust::String::lossy("OCCT geometry audit exception: " + occt_err_msg(ex)));
            } catch (...) {
            }
            return out;
        } catch (const std::exception& ex) {
            out.is_valid = false;
            try {
                out.issues.push_back(rust::String::lossy(std::string("Geometry audit error: ") + ex.what()));
            } catch (...) {
            }
            return out;
        } catch (...) {
            out.is_valid = false;
            try {
                out.issues.push_back(rust::String("Unknown exception during geometry audit"));
            } catch (...) {
            }
            return out;
        }
    } catch (...) {
        GeometryAuditFfiResult fallback{};
        fallback.is_valid = false;
        return fallback;
    }
}

ShapeHistoryFfi get_shape_history(const ShapeHandle& shape) {
    // Lock-free read: `face_history`, `deleted_a_faces`, and `deleted_b_faces` are plain C++
    // `std::vector`s populated exclusively during `ShapeHandle` construction before returning
    // across FFI and are strictly immutable thereafter (zero OCCT access).
    try {
        ShapeHistoryFfi out;
        for (const auto& rec : shape.face_history) {
            FaceHistoryEntryFfi e{};
            e.out_face_id = rec.out_face_id;
            e.role = rec.role;
            e.source_id = rec.source_id;
            e.split_index = rec.split_index;
            out.entries.push_back(e);
        }
        for (uint32_t d : shape.deleted_a_faces) {
            out.deleted_a_faces.push_back(d);
        }
        for (uint32_t d : shape.deleted_b_faces) {
            out.deleted_b_faces.push_back(d);
        }
        return out;
    } catch (...) {
        return ShapeHistoryFfi{};
    }
}

rust::Vec<EdgeAdjacencyFfi> get_edge_face_adjacency(const ShapeHandle& shape) {
    try {
        OcctScopedLock lock(g_occt_kernel_mutex);
        rust::Vec<EdgeAdjacencyFfi> out;
        if (shape.shape.IsNull()) {
            return out;
        }
        TopTools_IndexedMapOfShape face_map;
        TopExp::MapShapes(shape.shape, TopAbs_FACE, face_map);
        TopTools_IndexedMapOfShape edge_map;
        TopExp::MapShapes(shape.shape, TopAbs_EDGE, edge_map);
        TopTools_IndexedDataMapOfShapeListOfShape edge_faces;
        TopExp::MapShapesAndAncestors(shape.shape, TopAbs_EDGE, TopAbs_FACE, edge_faces);

        for (int ei = 1; ei <= edge_map.Extent(); ++ei) {
            const TopoDS_Shape& edge = edge_map(ei);
            uint32_t fa = 0;
            uint32_t fb = 0;
            if (edge_faces.Contains(edge)) {
                const TopTools_ListOfShape& fl = edge_faces.FindFromKey(edge);
                for (TopTools_ListOfShape::Iterator it(fl); it.More(); it.Next()) {
                    int fid = face_map.FindIndex(it.Value());
                    if (fid >= 1) {
                        if (fa == 0) {
                            fa = static_cast<uint32_t>(fid);
                        } else if (fb == 0 && static_cast<uint32_t>(fid) != fa) {
                            fb = static_cast<uint32_t>(fid);
                        }
                    }
                }
            }
            EdgeAdjacencyFfi adj{};
            adj.edge_id = static_cast<uint32_t>(ei);
            adj.face_a = fa;
            adj.face_b = fb;
            adj.mid_x = 0.0;
            adj.mid_y = 0.0;
            adj.mid_z = 0.0;
            adj.length_mm = 0.0;
            try {
                const TopoDS_Edge& te = TopoDS::Edge(edge);
                if (!BRep_Tool::Degenerated(te)) {
                    GProp_GProps lp;
                    BRepGProp::LinearProperties(te, lp);
                    if (std::isfinite(lp.Mass()) && lp.Mass() > 0.0) {
                        adj.length_mm = lp.Mass();
                    }
                    BRepAdaptor_Curve ac(te);
                    double u0 = ac.FirstParameter();
                    double u1 = ac.LastParameter();
                    if (std::isfinite(u0) && std::isfinite(u1)) {
                        gp_Pnt mp = ac.Value(0.5 * (u0 + u1));
                        if (std::isfinite(mp.X()) && std::isfinite(mp.Y()) && std::isfinite(mp.Z())) {
                            adj.mid_x = mp.X();
                            adj.mid_y = mp.Y();
                            adj.mid_z = mp.Z();
                        }
                    }
                }
            } catch (...) {
            }
            out.push_back(adj);
        }
        return out;
    } catch (...) {
        return rust::Vec<EdgeAdjacencyFfi>();
    }
}

rust::Vec<BrepPointProjectionFfi> project_points_to_brep_faces(
    const ShapeHandle& shape,
    rust::Slice<const double> pts_xyz,
    rust::Slice<const uint32_t> cand_face_ids,
    rust::Slice<const uint32_t> cand_offsets) {
    const size_t n_pts = pts_xyz.size() / 3;
    rust::Vec<BrepPointProjectionFfi> out;
    auto pad_remaining_invalid = [&]() {
        BrepPointProjectionFfi invalid{};
        invalid.closest_x = 0.0;
        invalid.closest_y = 0.0;
        invalid.closest_z = 0.0;
        invalid.normal_x = 0.0;
        invalid.normal_y = 0.0;
        invalid.normal_z = 1.0;
        invalid.signed_distance_mm = std::numeric_limits<double>::quiet_NaN();
        invalid.projection_residual_mm = std::numeric_limits<double>::quiet_NaN();
        invalid.face_id = 0;
        invalid.projection_status = 0;
        invalid.globally_certified = false;
        invalid.valid = false;
        while (out.size() < n_pts) {
            out.push_back(invalid);
        }
    };
    try {
        OcctScopedLock lock(g_occt_kernel_mutex);
        out.reserve(n_pts);
        if (shape.shape.IsNull() || n_pts == 0 || cand_offsets.size() != n_pts + 1) {
            pad_remaining_invalid();
            return out;
        }
        TopTools_IndexedMapOfShape face_map;
        TopExp::MapShapes(shape.shape, TopAbs_FACE, face_map);
        const int n_faces = face_map.Extent();
        if (n_faces == 0) {
            pad_remaining_invalid();
            return out;
        }

        // Precompute exact analytical OCCT B-Rep face AABBs (padded by face tolerance) once per call.
        // These exact boxes provide a mathematically sound lower bound `d_box(p, F_i) <= d(p, F_i)`
        // certifying global optimality across ALL `n_faces` even if tessellated BVH candidates missed a face.
        struct FaceBox {
            double xmin, ymin, zmin;
            double xmax, ymax, zmax;
            bool valid;
        };
        std::vector<FaceBox> face_boxes(static_cast<size_t>(n_faces) + 1, {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, false});
        for (int fi = 1; fi <= n_faces; ++fi) {
            try {
                const TopoDS_Face& f = TopoDS::Face(face_map(fi));
                Bnd_Box b;
                BRepBndLib::AddOptimal(f, b, Standard_False, Standard_False);
                if (!b.IsVoid()) {
                    double x0 = 0.0, y0 = 0.0, z0 = 0.0, x1 = 0.0, y1 = 0.0, z1 = 0.0;
                    b.Get(x0, y0, z0, x1, y1, z1);
                    const double tol = std::max(BRep_Tool::Tolerance(f), 0.0) + 1e-5;
                    if (std::isfinite(x0) && std::isfinite(y0) && std::isfinite(z0) &&
                        std::isfinite(x1) && std::isfinite(y1) && std::isfinite(z1)) {
                        face_boxes[static_cast<size_t>(fi)] = {
                            x0 - tol, y0 - tol, z0 - tol,
                            x1 + tol, y1 + tol, z1 + tol,
                            true
                        };
                    }
                }
            } catch (const Standard_Failure&) {
            }
        }

        auto box_lower_bound_dist = [](double px, double py, double pz, const FaceBox& fb) -> double {
            if (!fb.valid) {
                return 0.0; // Unknown box -> cannot prune safely; must evaluate face
            }
            const double dx = (px < fb.xmin) ? (fb.xmin - px) : ((px > fb.xmax) ? (px - fb.xmax) : 0.0);
            const double dy = (py < fb.ymin) ? (fb.ymin - py) : ((py > fb.ymax) ? (py - fb.ymax) : 0.0);
            const double dz = (pz < fb.zmin) ? (fb.zmin - pz) : ((pz > fb.zmax) ? (pz - fb.zmax) : 0.0);
            return std::sqrt(dx * dx + dy * dy + dz * dz);
        };

        std::vector<uint8_t> visited(static_cast<size_t>(n_faces) + 1, 0);

        for (size_t i = 0; i < n_pts; ++i) {
            BrepPointProjectionFfi res{};
            res.closest_x = 0.0;
            res.closest_y = 0.0;
            res.closest_z = 0.0;
            res.normal_x = 0.0;
            res.normal_y = 1.0;
            res.normal_z = 0.0;
            res.signed_distance_mm = std::numeric_limits<double>::quiet_NaN();
            res.projection_residual_mm = std::numeric_limits<double>::quiet_NaN();
            res.face_id = 0;
            res.projection_status = 0; // 0 = Invalid, 1 = Unverified, 2 = Valid
            res.globally_certified = false;
            res.valid = false;

            const double px = pts_xyz[i * 3];
            const double py = pts_xyz[i * 3 + 1];
            const double pz = pts_xyz[i * 3 + 2];
            if (!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(pz)) {
                out.push_back(res);
                continue;
            }
            const gp_Pnt p_pt(px, py, pz);
            const TopoDS_Vertex vtx = BRepBuilderAPI_MakeVertex(p_pt);

            const size_t start = static_cast<size_t>(cand_offsets[i]);
            const size_t end = std::min(static_cast<size_t>(cand_offsets[i + 1]), cand_face_ids.size());

            std::fill(visited.begin(), visited.end(), 0);
            double best_dist = std::numeric_limits<double>::infinity();
            gp_Pnt best_q = p_pt;
            uint32_t best_fid = 0;
            bool best_in_face_interior = false;
            bool any_face_eval_failed = false;

            auto eval_face = [&](uint32_t fid) {
                if (!valid_map_id(fid, face_map) || visited[fid]) {
                    return;
                }
                visited[fid] = 1;
                try {
                    const TopoDS_Face& f = TopoDS::Face(face_map(static_cast<int>(fid)));
                    BRepExtrema_DistShapeShape dist(vtx, f);
                    if (dist.IsDone() && dist.NbSolution() > 0) {
                        const double d = dist.Value();
                        if (std::isfinite(d) && d < best_dist) {
                            gp_Pnt q = dist.PointOnShape2(1);
                            if (std::isfinite(q.X()) && std::isfinite(q.Y()) && std::isfinite(q.Z())) {
                                best_dist = d;
                                best_q = q;
                                best_fid = fid;
                                best_in_face_interior =
                                    (dist.SupportTypeShape2(1) == BRepExtrema_IsInFace);
                            }
                        }
                    } else {
                        any_face_eval_failed = true;
                    }
                } catch (const Standard_Failure&) {
                    any_face_eval_failed = true;
                }
            };

            // Stage 1: Evaluate BVH candidate faces first to obtain a tight upper bound `best_dist`.
            for (size_t k = start; k < end; ++k) {
                eval_face(cand_face_ids[k]);
            }

            // Stage 2: Global exact AABB lower-bound certification pass over ALL `n_faces`.
            // Any unvisited face whose analytical B-Rep bounding box distance is <= `best_dist + 1e-6`
            // (or all faces if Stage 1 produced no upper bound) is evaluated so no small bore, fillet,
            // or narrow slot can ever be missed by the tessellated BVH candidate limit.
            for (int fi = 1; fi <= n_faces; ++fi) {
                const uint32_t ufid = static_cast<uint32_t>(fi);
                if (visited[ufid]) {
                    continue;
                }
                const double d_lb = box_lower_bound_dist(px, py, pz, face_boxes[ufid]);
                if (!std::isfinite(best_dist) || d_lb <= best_dist + 1e-6) {
                    eval_face(ufid);
                }
            }

            if (best_fid == 0 || !std::isfinite(best_dist)) {
                out.push_back(res);
                continue;
            }

            // Evaluate exact analytical outward unit normal & on-surface residual at closest point Q.
            // Never default an unknown or non-finite residual to 0.0: track `residual_verified`
            // explicitly and classify into Valid / Unverified / Invalid.
            gp_Vec n_out(0.0, 1.0, 0.0);
            bool have_normal = false;
            bool residual_verified = false;
            bool surface_eval_failed = false;
            double proj_residual_mm = std::numeric_limits<double>::quiet_NaN();
            try {
                const TopoDS_Face& wf = TopoDS::Face(face_map(static_cast<int>(best_fid)));
                const double face_tol = BRep_Tool::Tolerance(wf);
                if (std::isfinite(face_tol) && face_tol >= 0.0) {
                    proj_residual_mm = face_tol;
                } else {
                    surface_eval_failed = true;
                }
                Handle(Geom_Surface) gsurf = BRep_Tool::Surface(wf);
                if (!gsurf.IsNull()) {
                    double umin = 0.0, umax = 0.0, vmin = 0.0, vmax = 0.0;
                    BRepTools::UVBounds(wf, umin, umax, vmin, vmax);
                    GeomAPI_ProjectPointOnSurf proj(best_q, gsurf, umin, umax, vmin, vmax);
                    double u = 0.0, v = 0.0;
                    bool got_uv = false;
                    if (proj.NbPoints() > 0) {
                        proj.LowerDistanceParameters(u, v);
                        got_uv = std::isfinite(u) && std::isfinite(v);
                    } else {
                        GeomAPI_ProjectPointOnSurf proj_unbounded(best_q, gsurf);
                        if (proj_unbounded.NbPoints() > 0) {
                            proj_unbounded.LowerDistanceParameters(u, v);
                            got_uv = std::isfinite(u) && std::isfinite(v);
                        }
                    }
                    if (got_uv) {
                        BRepAdaptor_Surface asurf(wf, Standard_False);
                        gp_Pnt spt;
                        gp_Vec du, dv;
                        asurf.D1(u, v, spt, du, dv);
                        const double surf_gap = best_q.Distance(spt);
                        if (std::isfinite(surf_gap) && surf_gap >= 0.0 && std::isfinite(proj_residual_mm)) {
                            proj_residual_mm = std::max(proj_residual_mm, surf_gap);
                            residual_verified = true;
                        } else {
                            proj_residual_mm = std::numeric_limits<double>::quiet_NaN();
                            surface_eval_failed = true;
                        }
                        gp_Vec n = du.Crossed(dv);
                        if (wf.Orientation() == TopAbs_REVERSED) {
                            n.Reverse();
                        }
                        const double mag = n.Magnitude();
                        if (std::isfinite(mag) && mag > 1e-12) {
                            n_out = n * (1.0 / mag);
                            have_normal = true;
                        }
                    } else {
                        surface_eval_failed = true;
                    }
                } else {
                    surface_eval_failed = true;
                }
            } catch (const Standard_Failure&) {
                surface_eval_failed = true;
                proj_residual_mm = std::numeric_limits<double>::quiet_NaN();
            }

            const gp_Vec diff(best_q, p_pt);
            double sign = (have_normal && diff.Dot(n_out) < 0.0) ? -1.0 : 1.0;
            // On edges/vertices (acute convex/concave dihedrals) or degenerate UV poles,
            // dot(diff, face_normal) is ambiguous: classify strictly with BRepClass3d_SolidClassifier.
            if ((!best_in_face_interior || !have_normal) && best_dist > 1e-12) {
                try {
                    BRepClass3d_SolidClassifier cls(shape.shape, p_pt, 1e-7);
                    const TopAbs_State st = cls.State();
                    if (st == TopAbs_IN) {
                        sign = -1.0;
                    } else if (st == TopAbs_OUT) {
                        sign = 1.0;
                    }
                } catch (const Standard_Failure&) {
                }
            }
            if (!have_normal && best_dist > 1e-12) {
                n_out = diff * (sign / best_dist);
                have_normal = std::isfinite(n_out.X()) && std::isfinite(n_out.Y()) && std::isfinite(n_out.Z());
            }

            const bool geom_finite =
                std::isfinite(best_q.X()) && std::isfinite(best_q.Y()) && std::isfinite(best_q.Z()) &&
                std::isfinite(n_out.X()) && std::isfinite(n_out.Y()) && std::isfinite(n_out.Z()) &&
                std::isfinite(best_dist) && std::isfinite(sign);
            const bool residual_finite =
                std::isfinite(proj_residual_mm) && proj_residual_mm >= 0.0;

            res.closest_x = best_q.X();
            res.closest_y = best_q.Y();
            res.closest_z = best_q.Z();
            res.normal_x = n_out.X();
            res.normal_y = n_out.Y();
            res.normal_z = n_out.Z();
            res.signed_distance_mm = geom_finite ? (sign * best_dist) : std::numeric_limits<double>::quiet_NaN();
            res.projection_residual_mm = residual_finite ? proj_residual_mm : std::numeric_limits<double>::quiet_NaN();
            res.face_id = best_fid;

            if (!geom_finite || !residual_finite) {
                // Invalid: never coerce non-finite residual or geometry to 0.0 / certified!
                res.projection_status = 0;
                res.globally_certified = false;
                res.valid = false;
            } else if (any_face_eval_failed || surface_eval_failed || !residual_verified || !have_normal) {
                // Unverified: finite closest point & tolerance bound, but incomplete certification.
                res.projection_status = 1;
                res.globally_certified = false;
                res.valid = true;
            } else {
                // Valid & globally certified across all faces with finite verified surface residual.
                res.projection_status = 2;
                res.globally_certified = true;
                res.valid = true;
            }
            out.push_back(res);
        }
        return out;
    } catch (...) {
        pad_remaining_invalid();
        return out;
    }
}

uint64_t estimate_shape_native_memory_bytes(const ShapeHandle& shape) {
    try {
        OcctScopedLock lock(g_occt_kernel_mutex);
        if (shape.shape.IsNull()) {
            return 0;
        }
        uint64_t total = 256; // ShapeHandle & root TShape overhead

        TopTools_IndexedMapOfShape solids, shells, faces, wires, edges, vertices;
        TopExp::MapShapes(shape.shape, TopAbs_SOLID, solids);
        TopExp::MapShapes(shape.shape, TopAbs_SHELL, shells);
        TopExp::MapShapes(shape.shape, TopAbs_FACE, faces);
        TopExp::MapShapes(shape.shape, TopAbs_WIRE, wires);
        TopExp::MapShapes(shape.shape, TopAbs_EDGE, edges);
        TopExp::MapShapes(shape.shape, TopAbs_VERTEX, vertices);

        total += static_cast<uint64_t>(solids.Extent()) * 256;
        total += static_cast<uint64_t>(shells.Extent()) * 256;
        total += static_cast<uint64_t>(wires.Extent()) * 192;
        total += static_cast<uint64_t>(vertices.Extent()) * 160;

        // Walk every unique B-Rep face: BRep_TFace + analytical/NURBS surface poles/knots + embedded Poly_Triangulation
        for (int i = 1; i <= faces.Extent(); ++i) {
            total += 512; // BRep_TFace + TopLoc + bounding metadata
            try {
                const TopoDS_Face& f = TopoDS::Face(faces(i));
                Handle(Geom_Surface) surf = BRep_Tool::Surface(f);
                if (!surf.IsNull()) {
                    if (Handle(Geom_BSplineSurface) bs = Handle(Geom_BSplineSurface)::DownCast(surf); !bs.IsNull()) {
                        const uint64_t nu = static_cast<uint64_t>(std::max(bs->NbUPoles(), 0));
                        const uint64_t nv = static_cast<uint64_t>(std::max(bs->NbVPoles(), 0));
                        const uint64_t nku = static_cast<uint64_t>(std::max(bs->NbUKnots(), 0));
                        const uint64_t nkv = static_cast<uint64_t>(std::max(bs->NbVKnots(), 0));
                        total += 512 + nu * nv * (bs->IsURational() || bs->IsVRational() ? 32 : 24)
                            + (nku + nkv) * 24;
                    } else if (Handle(Geom_BezierSurface) bz = Handle(Geom_BezierSurface)::DownCast(surf); !bz.IsNull()) {
                        const uint64_t nu = static_cast<uint64_t>(std::max(bz->NbUPoles(), 0));
                        const uint64_t nv = static_cast<uint64_t>(std::max(bz->NbVPoles(), 0));
                        total += 256 + nu * nv * 32;
                    } else {
                        total += 192; // Plane / Cylinder / Cone / Sphere / Torus
                    }
                }
                TopLoc_Location loc;
                Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(f, loc);
                if (!tri.IsNull()) {
                    const uint64_t nn = static_cast<uint64_t>(std::max(tri->NbNodes(), 0));
                    const uint64_t nt = static_cast<uint64_t>(std::max(tri->NbTriangles(), 0));
                    uint64_t per_node = 24;
                    if (tri->HasUVNodes()) per_node += 16;
                    if (tri->HasNormals()) per_node += 12;
                    total += 256 + nn * per_node + nt * 12;
                }
            } catch (const Standard_Failure&) {
            }
        }

        // Walk every unique B-Rep edge: BRep_TEdge + 3D curve poles/knots
        for (int i = 1; i <= edges.Extent(); ++i) {
            total += 320;
            try {
                const TopoDS_Edge& e = TopoDS::Edge(edges(i));
                double first = 0.0, last = 0.0;
                Handle(Geom_Curve) crv = BRep_Tool::Curve(e, first, last);
                if (!crv.IsNull()) {
                    if (Handle(Geom_BSplineCurve) bc = Handle(Geom_BSplineCurve)::DownCast(crv); !bc.IsNull()) {
                        const uint64_t np = static_cast<uint64_t>(std::max(bc->NbPoles(), 0));
                        const uint64_t nk = static_cast<uint64_t>(std::max(bc->NbKnots(), 0));
                        total += 256 + np * (bc->IsRational() ? 32 : 24) + nk * 24;
                    } else if (Handle(Geom_BezierCurve) bz = Handle(Geom_BezierCurve)::DownCast(crv); !bz.IsNull()) {
                        const uint64_t np = static_cast<uint64_t>(std::max(bz->NbPoles(), 0));
                        total += 192 + np * 32;
                    } else {
                        total += 128;
                    }
                }
            } catch (const Standard_Failure&) {
            }
        }

        // Account for 2D PCurve BSpline/Bezier allocations attached to (edge, face) pairs
        TopTools_IndexedDataMapOfShapeListOfShape edge_to_faces;
        TopExp::MapShapesAndAncestors(shape.shape, TopAbs_EDGE, TopAbs_FACE, edge_to_faces);
        for (int i = 1; i <= edge_to_faces.Extent(); ++i) {
            try {
                const TopoDS_Edge& e = TopoDS::Edge(edge_to_faces.FindKey(i));
                const TopTools_ListOfShape& flist = edge_to_faces.FindFromIndex(i);
                for (TopTools_ListOfShape::Iterator it(flist); it.More(); it.Next()) {
                    const TopoDS_Face& f = TopoDS::Face(it.Value());
                    double pf = 0.0, pl = 0.0;
                    Handle(Geom2d_Curve) pc = BRep_Tool::CurveOnSurface(e, f, pf, pl);
                    if (!pc.IsNull()) {
                        if (Handle(Geom2d_BSplineCurve) pbs = Handle(Geom2d_BSplineCurve)::DownCast(pc); !pbs.IsNull()) {
                            const uint64_t np = static_cast<uint64_t>(std::max(pbs->NbPoles(), 0));
                            const uint64_t nk = static_cast<uint64_t>(std::max(pbs->NbKnots(), 0));
                            total += 192 + np * (pbs->IsRational() ? 24 : 16) + nk * 24;
                        } else if (Handle(Geom2d_BezierCurve) pbz = Handle(Geom2d_BezierCurve)::DownCast(pc); !pbz.IsNull()) {
                            const uint64_t np = static_cast<uint64_t>(std::max(pbz->NbPoles(), 0));
                            total += 128 + np * 24;
                        } else {
                            total += 96;
                        }
                    }
                }
            } catch (const Standard_Failure&) {
            }
        }

        shape.note_retire_bytes_hint(total);
        return total;
    } catch (...) {
        return 0;
    }
}

SurfaceContinuityFfiResult audit_surface_continuity(const ShapeHandle& shape) {
    SurfaceContinuityFfiResult out{};
    out.evaluated_edge_count = 0;
    out.g0_edge_count = 0;
    out.g1_edge_count = 0;
    out.g2_edge_count = 0;
    out.max_normal_angle_deg = 0.0;
    out.max_g1_angle_deg = 0.0;
    out.max_curvature_jump_rel = 0.0;
    out.max_edge_gap_mm = 0.0;
    out.max_vertex_tol_mm = 0.0;
    out.max_edge_tol_mm = 0.0;
    out.max_face_tol_mm = 0.0;
    out.adaptive_refinements = 0;
    out.total_samples_evaluated = 0;
    try {
        OcctScopedLock lock(g_occt_kernel_mutex);
        if (shape.shape.IsNull()) {
            return out;
        }
        TopTools_IndexedMapOfShape vertices;
        TopTools_IndexedMapOfShape edges;
        TopTools_IndexedMapOfShape faces;
        TopExp::MapShapes(shape.shape, TopAbs_VERTEX, vertices);
        TopExp::MapShapes(shape.shape, TopAbs_EDGE, edges);
        TopExp::MapShapes(shape.shape, TopAbs_FACE, faces);

        for (int i = 1; i <= vertices.Extent(); ++i) {
            double t = BRep_Tool::Tolerance(TopoDS::Vertex(vertices(i)));
            if (std::isfinite(t) && t > out.max_vertex_tol_mm) {
                out.max_vertex_tol_mm = t;
            }
        }
        for (int i = 1; i <= edges.Extent(); ++i) {
            double t = BRep_Tool::Tolerance(TopoDS::Edge(edges(i)));
            if (std::isfinite(t) && t > out.max_edge_tol_mm) {
                out.max_edge_tol_mm = t;
            }
        }
        for (int i = 1; i <= faces.Extent(); ++i) {
            double t = BRep_Tool::Tolerance(TopoDS::Face(faces(i)));
            if (std::isfinite(t) && t > out.max_face_tol_mm) {
                out.max_face_tol_mm = t;
            }
        }

        TopTools_IndexedDataMapOfShapeListOfShape edge_to_faces;
        TopExp::MapShapesAndAncestors(shape.shape, TopAbs_EDGE, TopAbs_FACE, edge_to_faces);
        constexpr double RAD_TO_DEG = 180.0 / 3.14159265358979323846;

        auto is_freeform_surf = [](GeomAbs_SurfaceType st) -> bool {
            return st == GeomAbs_BSplineSurface || st == GeomAbs_BezierSurface ||
                   st == GeomAbs_OffsetSurface || st == GeomAbs_SurfaceOfRevolution ||
                   st == GeomAbs_SurfaceOfExtrusion || st == GeomAbs_OtherSurface;
        };

        for (int ei = 1; ei <= edge_to_faces.Extent(); ++ei) {
            try {
                const TopoDS_Edge& te = TopoDS::Edge(edge_to_faces.FindKey(ei));
                if (BRep_Tool::Degenerated(te)) {
                    continue;
                }
                const TopTools_ListOfShape& flist = edge_to_faces.FindFromIndex(ei);
                TopoDS_Face fa, fb;
                int fa_idx = 0;
                int fb_idx = 0;
                for (TopTools_ListOfShape::Iterator it(flist); it.More(); it.Next()) {
                    const TopoDS_Face& cand = TopoDS::Face(it.Value());
                    int fid = faces.FindIndex(cand);
                    if (fid >= 1) {
                        if (fa_idx == 0) {
                            fa_idx = fid;
                            fa = cand;
                        } else if (fb_idx == 0 && fid != fa_idx) {
                            fb_idx = fid;
                            fb = cand;
                        }
                    }
                }
                if (fa_idx == 0 || fb_idx == 0) {
                    continue; // Seam or boundary edge with < 2 distinct incident faces
                }

                double pf_a = 0.0, pl_a = 0.0;
                double pf_b = 0.0, pl_b = 0.0;
                Handle(Geom2d_Curve) pc_a = BRep_Tool::CurveOnSurface(te, fa, pf_a, pl_a);
                Handle(Geom2d_Curve) pc_b = BRep_Tool::CurveOnSurface(te, fb, pf_b, pl_b);
                if (pc_a.IsNull() || pc_b.IsNull()
                    || !std::isfinite(pf_a) || !std::isfinite(pl_a)
                    || !std::isfinite(pf_b) || !std::isfinite(pl_b)) {
                    continue;
                }

                BRepAdaptor_Surface sa(fa, Standard_False);
                BRepAdaptor_Surface sb(fb, Standard_False);
                Handle(Geom_Surface) gs_b = BRep_Tool::Surface(fb);
                const bool edge_is_freeform =
                    is_freeform_surf(sa.GetType()) || is_freeform_surf(sb.GetType());

                struct EdgeSample {
                    bool valid = false;
                    double frac = 0.0;
                    double angle_deg = 0.0;
                    double curv_jump = 0.0;
                };

                double edge_max_angle_deg = -1.0;
                double edge_max_curv_jump = 0.0;
                bool edge_had_valid_sample = false;

                auto eval_station = [&](double frac) -> EdgeSample {
                    EdgeSample es;
                    es.frac = frac;
                    out.total_samples_evaluated += 1;
                    gp_Pnt2d uv_a = pc_a->Value(pf_a + frac * (pl_a - pf_a));
                    gp_Pnt2d uv_b = pc_b->Value(pf_b + frac * (pl_b - pf_b));
                    gp_Pnt pt_a = sa.Value(uv_a.X(), uv_a.Y());
                    gp_Pnt pt_b = sb.Value(uv_b.X(), uv_b.Y());
                    double gap_mm = pt_a.Distance(pt_b);
                    if (std::isfinite(gap_mm) && gap_mm > 1e-2 && !gs_b.IsNull()) {
                        ShapeAnalysis_Surface sas_b(gs_b);
                        gp_Pnt2d proj_uv = sas_b.ValueOfUV(pt_a, 1e-6);
                        gp_Pnt proj_pt = sb.Value(proj_uv.X(), proj_uv.Y());
                        double proj_gap = pt_a.Distance(proj_pt);
                        if (std::isfinite(proj_gap) && proj_gap < gap_mm) {
                            uv_b = proj_uv;
                            gap_mm = proj_gap;
                        }
                    }
                    if (std::isfinite(gap_mm) && gap_mm > out.max_edge_gap_mm) {
                        out.max_edge_gap_mm = gap_mm;
                    }

                    BRepLProp_SLProps pa(sa, uv_a.X(), uv_a.Y(), 2, 1e-6);
                    BRepLProp_SLProps pb(sb, uv_b.X(), uv_b.Y(), 2, 1e-6);
                    if (!pa.IsNormalDefined() || !pb.IsNormalDefined()) {
                        return es;
                    }
                    gp_Dir na = pa.Normal();
                    gp_Dir nb = pb.Normal();
                    if (fa.Orientation() == TopAbs_REVERSED) {
                        na.Reverse();
                    }
                    if (fb.Orientation() == TopAbs_REVERSED) {
                        nb.Reverse();
                    }
                    double cos_a = std::clamp(na.Dot(nb), -1.0, 1.0);
                    double angle_deg = std::acos(cos_a) * RAD_TO_DEG;
                    if (!std::isfinite(angle_deg)) {
                        return es;
                    }
                    es.valid = true;
                    es.angle_deg = angle_deg;
                    edge_had_valid_sample = true;
                    if (angle_deg > edge_max_angle_deg) {
                        edge_max_angle_deg = angle_deg;
                    }

                    if (pa.IsCurvatureDefined() && pb.IsCurvatureDefined()) {
                        double ha = pa.MeanCurvature();
                        double hb = pb.MeanCurvature();
                        if (fa.Orientation() == TopAbs_REVERSED) ha = -ha;
                        if (fb.Orientation() == TopAbs_REVERSED) hb = -hb;
                        double ka = pa.GaussianCurvature();
                        double kb = pb.GaussianCurvature();
                        if (std::isfinite(ha) && std::isfinite(hb)) {
                            double h_scale = std::max(std::abs(ha), std::abs(hb));
                            if (h_scale > 1e-6) {
                                es.curv_jump = std::max(es.curv_jump, std::abs(ha - hb) / h_scale);
                            }
                        }
                        if (std::isfinite(ka) && std::isfinite(kb)) {
                            double k_scale = std::max(std::abs(ka), std::abs(kb));
                            if (k_scale > 1e-9) {
                                es.curv_jump = std::max(es.curv_jump, std::abs(ka - kb) / k_scale);
                            }
                        }
                        if (es.curv_jump > edge_max_curv_jump) {
                            edge_max_curv_jump = es.curv_jump;
                        }
                    }
                    return es;
                };

                // Stage 1: 5 coarse stations along each interior edge.
                static constexpr double kEdgeFracs[5] = {0.1, 0.3, 0.5, 0.7, 0.9};
                std::vector<EdgeSample> samples;
                samples.reserve(16);
                for (double frac : kEdgeFracs) {
                    samples.push_back(eval_station(frac));
                }

                // Stage 2: Adaptive G2 refinement on freeform edges or intervals with significant
                // tangent/curvature gradient (up to 2 subdivision levels + near-endpoint guards).
                bool refined_edge = false;
                if (edge_is_freeform) {
                    eval_station(0.02);
                    eval_station(0.98);
                    refined_edge = true;
                }
                for (size_t s = 0; s + 1 < samples.size(); ++s) {
                    const auto& a_s = samples[s];
                    const auto& b_s = samples[s + 1];
                    const bool needs_subdiv =
                        edge_is_freeform ||
                        (a_s.valid && b_s.valid &&
                         (std::abs(a_s.angle_deg - b_s.angle_deg) > 0.25 ||
                          std::abs(a_s.curv_jump - b_s.curv_jump) > 0.02 ||
                          (std::max(a_s.angle_deg, b_s.angle_deg) > 0.5 &&
                           std::max(a_s.angle_deg, b_s.angle_deg) < 2.0)));
                    if (needs_subdiv) {
                        const double mid = 0.5 * (a_s.frac + b_s.frac);
                        EdgeSample m_s = eval_station(mid);
                        refined_edge = true;
                        if (m_s.valid && a_s.valid && b_s.valid &&
                            (std::abs(m_s.curv_jump - a_s.curv_jump) > 0.02 ||
                             std::abs(b_s.curv_jump - m_s.curv_jump) > 0.02 ||
                             std::abs(m_s.angle_deg - a_s.angle_deg) > 0.25 ||
                             std::abs(b_s.angle_deg - m_s.angle_deg) > 0.25)) {
                            eval_station(0.5 * (a_s.frac + mid));
                            eval_station(0.5 * (mid + b_s.frac));
                        }
                    }
                }
                if (refined_edge) {
                    out.adaptive_refinements += 1;
                }

                if (!edge_had_valid_sample) {
                    continue;
                }
                double angle_deg = edge_max_angle_deg;
                double curv_jump = edge_max_curv_jump;

                out.evaluated_edge_count += 1;
                if (angle_deg > out.max_normal_angle_deg) {
                    out.max_normal_angle_deg = angle_deg;
                }
                if (angle_deg > 1.0) {
                    out.g0_edge_count += 1;
                } else {
                    if (angle_deg > out.max_g1_angle_deg) {
                        out.max_g1_angle_deg = angle_deg;
                    }
                    if (curv_jump > out.max_curvature_jump_rel) {
                        out.max_curvature_jump_rel = curv_jump;
                    }
                    if (curv_jump > 0.05) {
                        out.g1_edge_count += 1;
                    } else {
                        out.g2_edge_count += 1;
                    }
                }
            } catch (const Standard_Failure&) {
            }
        }
        return out;
    } catch (...) {
        return out;
    }
}

BooleanRecoveryFfi get_boolean_recovery_report(const ShapeHandle& shape) {
    BooleanRecoveryFfi out{};
    out.used_boolean = shape.boolean_recovery.used_boolean;
    out.stage_used = shape.boolean_recovery.stage_used;
    out.healing_applied = shape.boolean_recovery.healing_applied;
    out.fuzzy_used_mm = shape.boolean_recovery.fuzzy_used_mm;
    out.max_allowed_fuzzy_mm = shape.boolean_recovery.max_allowed_fuzzy_mm;
    out.min_edge_length_mm = shape.boolean_recovery.min_edge_length_mm;
    out.model_scale_mm = shape.boolean_recovery.model_scale_mm;
    out.max_existing_tol_mm = shape.boolean_recovery.max_existing_tol_mm;
    out.min_gap_guard_mm = shape.boolean_recovery.min_gap_guard_mm;
    out.healing_ambiguous_faces = shape.boolean_recovery.healing_ambiguous_faces;
    out.healing_unmatched_faces = shape.boolean_recovery.healing_unmatched_faces;
    return out;
}

HealingMatchAuditFfi audit_healing_face_match(const ShapeHandle& orig, const ShapeHandle& healed) {
    HealingMatchAuditFfi out{};
    out.orig_face_count = 0;
    out.healed_face_count = 0;
    out.matched_count = 0;
    out.ambiguous_count = 0;
    out.unmatched_count = 0;
    try {
        OcctScopedLock lock(g_occt_kernel_mutex);
        if (orig.shape.IsNull() || healed.shape.IsNull()) {
            return out;
        }
        TopTools_IndexedMapOfShape orig_faces, cur_faces;
        TopExp::MapShapes(orig.shape, TopAbs_FACE, orig_faces);
        TopExp::MapShapes(healed.shape, TopAbs_FACE, cur_faces);
        out.orig_face_count = safe_map_extent(orig_faces);
        out.healed_face_count = safe_map_extent(cur_faces);
        if (orig_faces.IsEmpty() || cur_faces.IsEmpty()) {
            out.unmatched_count = out.orig_face_count;
            return out;
        }

        Bnd_Box bb;
        BRepBndLib::Add(orig.shape, bb, Standard_False);
        double char_scale_mm = 10.0;
        if (!bb.IsVoid()) {
            double xmin = 0.0, ymin = 0.0, zmin = 0.0, xmax = 0.0, ymax = 0.0, zmax = 0.0;
            bb.Get(xmin, ymin, zmin, xmax, ymax, zmax);
            double diag = std::sqrt(
                (xmax - xmin) * (xmax - xmin) +
                (ymax - ymin) * (ymax - ymin) +
                (zmax - zmin) * (zmax - zmin));
            if (std::isfinite(diag) && diag > 1e-6) {
                char_scale_mm = diag;
            }
        }

        std::vector<FaceMatchGeomCpp> src_geoms;
        src_geoms.reserve(static_cast<size_t>(orig_faces.Extent()));
        for (int i = 1; i <= orig_faces.Extent(); ++i) {
            src_geoms.push_back(extract_face_match_geom(TopoDS::Face(orig_faces(i))));
        }
        std::vector<FaceMatchGeomCpp> cur_geoms(static_cast<size_t>(cur_faces.Extent()) + 1);
        for (int j = 1; j <= cur_faces.Extent(); ++j) {
            cur_geoms[static_cast<size_t>(j)] = extract_face_match_geom(TopoDS::Face(cur_faces(j)));
        }
        std::vector<bool> claimed(static_cast<size_t>(cur_faces.Extent()) + 1, false);
        StrictFaceMatchResultCpp res = match_healed_faces_strict(
            src_geoms, cur_geoms, claimed, char_scale_mm);
        out.matched_count = res.matched_count;
        out.ambiguous_count = res.ambiguous_count;
        out.unmatched_count = res.unmatched_count;
        for (size_t i = 0; i < res.matched_cur_index.size(); ++i) {
            if (res.matched_cur_index[i] >= 1) {
                out.matched_orig_ids.push_back(static_cast<uint32_t>(i + 1));
                out.matched_healed_ids.push_back(static_cast<uint32_t>(res.matched_cur_index[i]));
            }
        }
        return out;
    } catch (...) {
        return out;
    }
}

BipartiteAssignmentAuditFfi solve_bipartite_face_assignment_ffi(
    uint32_t n_src,
    uint32_t n_cur,
    rust::Slice<const double> flat_costs) {
    BipartiteAssignmentAuditFfi out{};
    out.matched_count = 0;
    out.ambiguous_count = 0;
    out.unmatched_count = 0;
    try {
        if (n_src == 0 || n_cur == 0 || n_src > 4096 || n_cur > 4096) {
            return out;
        }
        const uint64_t expected_len =
            static_cast<uint64_t>(n_src) * static_cast<uint64_t>(n_cur);
        if (static_cast<uint64_t>(flat_costs.size()) < expected_len) {
            return out;
        }
        std::vector<std::vector<std::pair<int, double>>> valid_edges(static_cast<size_t>(n_src));
        for (uint32_t i = 0; i < n_src; ++i) {
            for (uint32_t j = 0; j < n_cur; ++j) {
                const double sc =
                    flat_costs[static_cast<size_t>(i) * static_cast<size_t>(n_cur) + static_cast<size_t>(j)];
                if (std::isfinite(sc) && sc >= 0.0 && sc < 9.5) {
                    valid_edges[static_cast<size_t>(i)].push_back({static_cast<int>(j + 1), sc});
                }
            }
        }
        StrictFaceMatchResultCpp res = solve_bipartite_global_with_ambiguity(
            static_cast<size_t>(n_src), static_cast<size_t>(n_cur) + 1, valid_edges);
        out.matched_count = res.matched_count;
        out.ambiguous_count = res.ambiguous_count;
        out.unmatched_count = res.unmatched_count;
        for (size_t i = 0; i < res.matched_cur_index.size(); ++i) {
            out.assigned_cur_1based.push_back(static_cast<uint32_t>(std::max(0, res.matched_cur_index[i])));
            out.is_ambiguous.push_back(res.is_ambiguous[i]);
        }
        return out;
    } catch (...) {
        return out;
    }
}

bool check_healing_geom_prerequisites_ffi(
    bool is_planar,
    bool has_normal_a,
    bool has_normal_b,
    bool has_curv_a,
    bool has_curv_b) {
    return check_healing_geom_prerequisites_cpp(
        is_planar, has_normal_a, has_normal_b, has_curv_a, has_curv_b);
}

OcctMutexProfileFfi get_occt_mutex_profile() {
    const FairMutexGlobalProfile p = global_occt_kernel_mutex().global_profile();
    OcctMutexProfileFfi out{};
    out.acquisitions = p.acquisitions;
    out.contended = p.contended;
    out.total_wait_ns = p.total_wait_ns;
    out.max_wait_ns = p.max_wait_ns;
    return out;
}

void reset_occt_mutex_profile() {
    global_occt_kernel_mutex().reset_global_profile();
}

OcctGlobalMutexProfileFfi get_occt_global_mutex_profile() {
    const FairMutexGlobalProfile p = global_occt_kernel_mutex().global_profile();
    OcctGlobalMutexProfileFfi out{};
    out.acquisitions = p.acquisitions;
    out.contended = p.contended;
    out.cancelled_waits = p.cancelled_waits;
    out.total_wait_ns = p.total_wait_ns;
    out.cancelled_wait_ns = p.cancelled_wait_ns;
    out.max_wait_ns = p.max_wait_ns;
    out.total_hold_ns = p.total_hold_ns;
    return out;
}

OcctThreadMutexProfileFfi get_occt_thread_mutex_profile() {
    const FairMutexThreadProfile& p = current_thread_occt_mutex_profile();
    OcctThreadMutexProfileFfi out{};
    out.acquisitions = p.acquisitions;
    out.contended = p.contended;
    out.cancelled_waits = p.cancelled_waits;
    out.total_wait_ns = p.total_wait_ns;
    out.cancelled_wait_ns = p.cancelled_wait_ns;
    out.max_wait_ns = p.max_wait_ns;
    out.total_hold_ns = p.total_hold_ns;
    return out;
}

void reset_occt_thread_mutex_profile() {
    reset_current_thread_occt_mutex_profile();
}

OcctRetirementTelemetryFfi get_occt_retirement_telemetry() {
    const RetirementTelemetrySnapshot t = global_occt_retire_queue().telemetry();
    OcctRetirementTelemetryFfi out{};
    out.deferred_total = t.deferred_total;
    out.drained_total = t.drained_total;
    out.inline_destroyed_total = t.inline_destroyed_total;
    out.backpressure_sync_total = t.backpressure_sync_total;
    out.pending_count = t.pending_count;
    out.high_water_count = t.high_water_count;
    out.pending_bytes = t.pending_bytes;
    out.high_water_bytes = t.high_water_bytes;
    out.max_slots = t.max_slots;
    out.max_bytes = t.max_bytes;
    return out;
}

void reset_occt_retirement_telemetry() {
    global_occt_retire_queue().reset_telemetry();
}

uint64_t drain_retired_occt_resources() {
    return global_occt_retire_queue().drain_all(global_occt_kernel_mutex());
}

OcctRetireCapsFfi set_occt_retirement_caps_for_test(uint64_t max_slots, uint64_t max_bytes) {
    const auto prev = global_occt_retire_queue().set_caps(max_slots, max_bytes);
    OcctRetireCapsFfi out{};
    out.max_slots = prev.first;
    out.max_bytes = prev.second;
    return out;
}

rust::String occt_version_string() {
    return rust::String(OCC_VERSION_COMPLETE);
}

MeshBrepAuditFfi verify_mesh_against_brep_exhaustive(
    const ShapeHandle& shape,
    rust::Slice<const double> world_xyz,
    rust::Slice<const uint32_t> vert_face_ids,
    rust::Slice<const uint32_t> indices,
    rust::Slice<const MeshFaceCheckFfi> mesh_faces,
    double vertex_tol_mm,
    double coord_tol_f64_mm,
    double legacy_coord_tol_mm) {
    MeshBrepAuditFfi out{};
    out.ok = false;
    out.checked_faces = 0;
    out.checked_vertices = 0;
    out.checked_triangles = 0;
    out.max_vertex_error_mm = 0.0;
    out.max_face_area_rel_error = 0.0;
    out.failed_face_id = 0;

    auto fail = [&](uint32_t fid, const std::string& msg) -> MeshBrepAuditFfi {
        out.ok = false;
        out.failed_face_id = fid;
        out.error = rust::String(msg);
        return out;
    };

    try {
        OcctScopedLock lock(g_occt_kernel_mutex, "VerifyMeshBrepExhaustive");
        if (shape.shape.IsNull()) {
            return fail(0, "Pre-Solve-Konsistenzfehler: Leerer BrepSolid bei erschoepfender Mesh-Pruefung.");
        }
        if (!std::isfinite(vertex_tol_mm) || vertex_tol_mm <= 0.0 ||
            !std::isfinite(coord_tol_f64_mm) || coord_tol_f64_mm <= 0.0 ||
            !std::isfinite(legacy_coord_tol_mm) || legacy_coord_tol_mm <= 0.0) {
            return fail(0, "Pre-Solve-Konsistenzfehler: Ungueltige Toleranzparameter fuer Mesh-Pruefung.");
        }

        const size_t n_verts = vert_face_ids.size();
        if (n_verts < 4 || world_xyz.size() != n_verts * 3 ||
            indices.size() < 12 || (indices.size() % 3) != 0) {
            return fail(0, "Pre-Solve-Konsistenzfehler: Ungueltige Vertex-/Index-Pufferlaengen bei Mesh-Pruefung.");
        }
        const size_t n_tris = indices.size() / 3;

        TopTools_IndexedMapOfShape face_map;
        TopExp::MapShapes(shape.shape, TopAbs_FACE, face_map);
        const int n_faces = face_map.Extent();
        if (n_faces <= 0 || mesh_faces.size() != static_cast<size_t>(n_faces)) {
            return fail(
                0,
                "Pre-Solve-Konsistenzfehler: RenderMesh Face-Anzahl (" +
                    std::to_string(mesh_faces.size()) + ") stimmt nicht mit BrepSolid (" +
                    std::to_string(n_faces) + ") ueberein.");
        }

        struct FaceVerifyData {
            TopoDS_Face face;
            uint8_t surface_type = 6;
            bool is_planar = false;
            bool reversed = false;
            double brep_area = 0.0;
            gp_Pnt brep_com = gp_Pnt(0.0, 0.0, 0.0);
            double face_tol = 1e-6;
            double eff_vertex_tol = 1e-3;
            double face_coord_tol = 1e-3;
            double bmin_x = 0.0, bmin_y = 0.0, bmin_z = 0.0;
            double bmax_x = 0.0, bmax_y = 0.0, bmax_z = 0.0;
            bool has_bbox = false;
            double bbox_diag = 1.0;

            gp_Pln pln;
            gp_Vec plane_normal = gp_Vec(0.0, 0.0, 1.0);
            gp_Cylinder cyl;
            gp_Cone cone;
            gp_Sphere sph;
            gp_Torus tor;

            TopLoc_Location surf_loc;
            bool has_surf_loc = false;
            gp_Trsf surf_loc_inv;
            Handle(Geom_Surface) raw_surf;
            Handle(ShapeAnalysis_Surface) sas;

            std::unique_ptr<BRepTopAdaptor_FClass2d> fclass;
            bool fclass_attempted = false;

            struct FastEdge {
                uint8_t kind = 0; // 1 = Line, 2 = Circle
                double first = 0.0;
                double last = 0.0;
                gp_Lin lin;
                gp_Circ circ;
                gp_Pnt p0 = gp_Pnt(0.0, 0.0, 0.0);
                gp_Vec dir = gp_Vec(0.0, 0.0, 1.0);
                double span = 0.0;
                double radius = 0.0;
                bool full_circle = false;
            };
            std::vector<FastEdge> fast_edges;
            bool edges_extracted = false;
            bool all_edges_fast = false;

            // Exact closed-form planar Jordan-loop trim classifier (Lines + full Circles)
            struct PlanarCircle2d {
                double cu = 0.0, cv = 0.0, r = 0.0;
            };
            struct PlanarSeg2d {
                double u0 = 0.0, v0 = 0.0, u1 = 0.0, v1 = 0.0;
            };
            bool planar_fast_checked = false;
            bool planar_fast_valid = false;
            std::vector<PlanarCircle2d> planar_circles;
            std::vector<std::vector<PlanarSeg2d>> planar_poly_loops;

            // Exact closed-form full-360° coaxial cylinder band trim classifier
            bool cyl_band_checked = false;
            bool cyl_band_valid = false;
            double cyl_vmin = 0.0, cyl_vmax = 0.0;

            // Topological & parametric degeneracy / periodicity metadata
            size_t edge_count = 0;
            size_t non_degen_edge_count = 0;
            bool has_uv_bounds = false;
            double umin = 0.0, umax = 0.0, vmin = 0.0, vmax = 0.0;
            double uv_bbox_area = 0.0;
            bool u_periodic = false;
            double u_period = 0.0;
            bool v_periodic = false;
            double v_period = 0.0;
            bool is_degenerate_face = false;
            double real_bbox_diag = 0.0;

            uint64_t tri_count = 0;
            double tri_area_sum = 0.0;
            double wc_x = 0.0, wc_y = 0.0, wc_z = 0.0;
            double max_tri_edge_mm = 0.0;
            std::vector<uint32_t> tri_indices;
        };

        std::vector<FaceVerifyData> faces(static_cast<size_t>(n_faces) + 1);
        double total_brep_area = 0.0;

        auto unit_vec3 = [](double x, double y, double z, gp_Vec& out_v) -> bool {
            if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
                return false;
            }
            const double m = std::sqrt(x * x + y * y + z * z);
            if (!std::isfinite(m) || m <= 1e-12) {
                return false;
            }
            out_v = gp_Vec(x / m, y / m, z / m);
            return true;
        };

        // 1. Exhaustive per-face metadata & analytical surface check across ALL 1..=n_faces (ZERO cap!)
        for (int fi = 1; fi <= n_faces; ++fi) {
            const uint32_t ufid = static_cast<uint32_t>(fi);
            const MeshFaceCheckFfi& mf = mesh_faces[static_cast<size_t>(fi - 1)];
            if (mf.id != ufid) {
                return fail(
                    ufid,
                    "Pre-Solve-Konsistenzfehler: Erwartete kanonische Face-ID #" +
                        std::to_string(ufid) + ", erhalten #" + std::to_string(mf.id) + ".");
            }
            if (!std::isfinite(mf.area_mm2) || mf.area_mm2 < 0.0 ||
                !std::isfinite(mf.cx_f64) || !std::isfinite(mf.cy_f64) || !std::isfinite(mf.cz_f64) ||
                !std::isfinite(mf.nx) || !std::isfinite(mf.ny) || !std::isfinite(mf.nz) ||
                !std::isfinite(mf.radius_mm) ||
                !std::isfinite(mf.axis_ox_f64) || !std::isfinite(mf.axis_oy_f64) || !std::isfinite(mf.axis_oz_f64)) {
                return fail(ufid, "Pre-Solve-Konsistenzfehler: Nicht-endliche Face-Metadaten bei Face #" + std::to_string(ufid) + ".");
            }

            FaceVerifyData& fd = faces[static_cast<size_t>(fi)];
            fd.face = TopoDS::Face(face_map(fi));
            fd.reversed = (fd.face.Orientation() == TopAbs_REVERSED);
            const double raw_ftol = BRep_Tool::Tolerance(fd.face);
            fd.face_tol = (std::isfinite(raw_ftol) && raw_ftol >= 0.0) ? raw_ftol : 1e-6;
            fd.eff_vertex_tol = std::max(vertex_tol_mm, std::min(2.0 * fd.face_tol, 0.5));
            fd.face_coord_tol = mf.has_exact_centroid_f64 ? coord_tol_f64_mm : legacy_coord_tol_mm;

            GProp_GProps sprops;
            BRepGProp::SurfaceProperties(fd.face, sprops);
            fd.brep_area = sprops.Mass();
            fd.brep_com = sprops.CentreOfMass();
            if (!std::isfinite(fd.brep_area) || fd.brep_area < 0.0 ||
                !std::isfinite(fd.brep_com.X()) || !std::isfinite(fd.brep_com.Y()) || !std::isfinite(fd.brep_com.Z())) {
                return fail(ufid, "Pre-Solve-Konsistenzfehler: Ungueltige OCCT-Flaecheneigenschaften bei Face #" + std::to_string(ufid) + ".");
            }
            total_brep_area += fd.brep_area;

            const double area_diff = std::abs(mf.area_mm2 - fd.brep_area);
            const double area_allow = std::max(2e-3 * std::max(fd.brep_area, mf.area_mm2), 1e-9);
            if (area_diff > area_allow) {
                return fail(
                    ufid,
                    "Pre-Solve-Konsistenzfehler: RenderMesh Face-Flaeche #" + std::to_string(ufid) +
                        " (" + std::to_string(mf.area_mm2) + " mm^2) weicht von BrepSolid (" +
                        std::to_string(fd.brep_area) + " mm^2) ab.");
            }

            const gp_Pnt mf_com(mf.cx_f64, mf.cy_f64, mf.cz_f64);
            const double com_dist = mf_com.Distance(fd.brep_com);
            if (!std::isfinite(com_dist) || com_dist > std::max(fd.face_coord_tol, 2.0 * fd.face_tol)) {
                return fail(
                    ufid,
                    "Pre-Solve-Konsistenzfehler: Face-Schwerpunkt #" + std::to_string(ufid) +
                        " weicht um " + std::to_string(com_dist) + " mm vom BrepSolid ab.");
            }

            Bnd_Box fbox;
            BRepBndLib::AddOptimal(fd.face, fbox, Standard_False, Standard_False);
            if (fbox.IsVoid()) {
                BRepBndLib::Add(fd.face, fbox, Standard_False);
            }
            if (!fbox.IsVoid()) {
                double x0 = 0.0, y0 = 0.0, z0 = 0.0, x1 = 0.0, y1 = 0.0, z1 = 0.0;
                fbox.Get(x0, y0, z0, x1, y1, z1);
                if (std::isfinite(x0) && std::isfinite(y0) && std::isfinite(z0) &&
                    std::isfinite(x1) && std::isfinite(y1) && std::isfinite(z1)) {
                    fd.bmin_x = x0; fd.bmin_y = y0; fd.bmin_z = z0;
                    fd.bmax_x = x1; fd.bmax_y = y1; fd.bmax_z = z1;
                    fd.has_bbox = true;
                    const double dx = x1 - x0, dy = y1 - y0, dz = z1 - z0;
                    fd.real_bbox_diag = std::sqrt(dx * dx + dy * dy + dz * dz);
                    fd.bbox_diag = std::max(fd.real_bbox_diag, 1.0);
                }
            }

            // Count topological boundary edges vs non-degenerate edges & capture 2D UV bounds
            for (TopExp_Explorer eexp(fd.face, TopAbs_EDGE); eexp.More(); eexp.Next()) {
                ++fd.edge_count;
                const TopoDS_Edge& te = TopoDS::Edge(eexp.Current());
                if (!BRep_Tool::Degenerated(te)) {
                    ++fd.non_degen_edge_count;
                }
            }
            {
                double u0 = 0.0, u1 = 0.0, v0 = 0.0, v1 = 0.0;
                BRepTools::UVBounds(fd.face, u0, u1, v0, v1);
                if (std::isfinite(u0) && std::isfinite(u1) &&
                    std::isfinite(v0) && std::isfinite(v1)) {
                    fd.umin = std::min(u0, u1);
                    fd.umax = std::max(u0, u1);
                    fd.vmin = std::min(v0, v1);
                    fd.vmax = std::max(v0, v1);
                    fd.has_uv_bounds = true;
                    fd.uv_bbox_area = (fd.umax - fd.umin) * (fd.vmax - fd.vmin);
                }
            }

            // Exempt ONLY truly degenerate OCCT faces from triangle coverage:
            //   - area <= 1e-12 mm^2, OR
            //   - all boundary edges are BRep_Tool::Degenerated (with edge_count > 0), OR
            //   - collapsed 2D UV bounding area <= 1e-18.
            // Genuine positive-area micro-faces (e.g. 0.008 x 0.008 mm = 6.4e-5 mm^2) are NEVER exempted!
            constexpr double kDegenerateFaceAreaMm2 = 1e-12;
            constexpr double kDegenerateUvArea = 1e-18;
            fd.is_degenerate_face =
                (fd.brep_area <= kDegenerateFaceAreaMm2) ||
                (fd.edge_count > 0 && fd.non_degen_edge_count == 0) ||
                (fd.has_uv_bounds && fd.uv_bbox_area <= kDegenerateUvArea);

            BRepAdaptor_Surface surf(fd.face, Standard_True);
            switch (surf.GetType()) {
                case GeomAbs_Plane: fd.surface_type = 0; break;
                case GeomAbs_Cylinder: fd.surface_type = 1; break;
                case GeomAbs_Cone: fd.surface_type = 2; break;
                case GeomAbs_Sphere: fd.surface_type = 3; break;
                case GeomAbs_Torus: fd.surface_type = 4; break;
                case GeomAbs_BSplineSurface:
                case GeomAbs_BezierSurface: fd.surface_type = 5; break;
                default: fd.surface_type = 6; break;
            }
            if (mf.surface_type != fd.surface_type) {
                return fail(
                    ufid,
                    "Pre-Solve-Konsistenzfehler: Oberflaechentyp von RenderMesh Face #" +
                        std::to_string(ufid) + " (" + std::to_string(mf.surface_type) +
                        ") stimmt nicht mit BrepSolid (" + std::to_string(fd.surface_type) + ") ueberein.");
            }

            if (fd.surface_type == 0) {
                fd.is_planar = true;
                fd.pln = surf.Plane();
                const gp_Dir out_dir = planar_face_outward_normal(fd.face, surf);
                fd.plane_normal = gp_Vec(out_dir);
                gp_Vec mf_n;
                if (!unit_vec3(static_cast<double>(mf.nx), static_cast<double>(mf.ny), static_cast<double>(mf.nz), mf_n)) {
                    return fail(ufid, "Pre-Solve-Konsistenzfehler: Ungueltige Normale bei planarer Face #" + std::to_string(ufid) + ".");
                }
                const double ndot = mf_n.Dot(fd.plane_normal);
                if (!std::isfinite(ndot) || ndot < 0.995) {
                    return fail(
                        ufid,
                        "Pre-Solve-Konsistenzfehler: Planare Face-Normale #" + std::to_string(ufid) +
                            " stimmt nicht mit BrepSolid ueberein (dot=" + std::to_string(ndot) + ").");
                }
            } else if (fd.surface_type == 1) {
                fd.cyl = surf.Cylinder();
                const double r_brep = fd.cyl.Radius();
                const double r_allow = std::max(1e-3 * r_brep, 1e-3);
                if (std::abs(mf.radius_mm - r_brep) > r_allow) {
                    return fail(
                        ufid,
                        "Pre-Solve-Konsistenzfehler: Zylinderradius von Face #" + std::to_string(ufid) +
                            " (" + std::to_string(mf.radius_mm) + " mm) weicht von BrepSolid (" +
                            std::to_string(r_brep) + " mm) ab.");
                }
                gp_Vec mf_ax;
                if (!unit_vec3(static_cast<double>(mf.nx), static_cast<double>(mf.ny), static_cast<double>(mf.nz), mf_ax)) {
                    return fail(ufid, "Pre-Solve-Konsistenzfehler: Ungueltige Zylinderachse bei Face #" + std::to_string(ufid) + ".");
                }
                const gp_Vec s_ax(fd.cyl.Axis().Direction());
                if (std::abs(mf_ax.Dot(s_ax)) < 0.995) {
                    return fail(
                        ufid,
                        "Pre-Solve-Konsistenzfehler: Zylinderachse von Face #" + std::to_string(ufid) +
                            " stimmt nicht mit BrepSolid ueberein.");
                }
                const gp_Pnt ax_loc = fd.cyl.Location();
                const double axial_proj = gp_Vec(ax_loc, fd.brep_com).Dot(s_ax);
                const gp_Pnt expected_ax_mid(
                    ax_loc.X() + s_ax.X() * axial_proj,
                    ax_loc.Y() + s_ax.Y() * axial_proj,
                    ax_loc.Z() + s_ax.Z() * axial_proj);
                const gp_Pnt mf_ax_mid(mf.axis_ox_f64, mf.axis_oy_f64, mf.axis_oz_f64);
                const double ax_tol = mf.has_exact_axis_f64 ? coord_tol_f64_mm : legacy_coord_tol_mm;
                const double d_ax = mf_ax_mid.Distance(expected_ax_mid);
                if (!std::isfinite(d_ax) || d_ax > std::max(ax_tol, 2.0 * fd.face_tol)) {
                    return fail(
                        ufid,
                        "Pre-Solve-Konsistenzfehler: Zylinderachsenposition von Face #" + std::to_string(ufid) +
                            " weicht um " + std::to_string(d_ax) + " mm vom BrepSolid ab.");
                }
            } else if (fd.surface_type == 2) {
                fd.cone = surf.Cone();
                gp_Vec mf_ax;
                if (unit_vec3(static_cast<double>(mf.nx), static_cast<double>(mf.ny), static_cast<double>(mf.nz), mf_ax)) {
                    const gp_Vec s_ax(fd.cone.Axis().Direction());
                    if (std::abs(mf_ax.Dot(s_ax)) < 0.995) {
                        return fail(
                            ufid,
                            "Pre-Solve-Konsistenzfehler: Kegelachse von Face #" + std::to_string(ufid) +
                                " stimmt nicht mit BrepSolid ueberein.");
                    }
                }
            } else if (fd.surface_type == 3) {
                fd.sph = surf.Sphere();
            } else if (fd.surface_type == 4) {
                fd.tor = surf.Torus();
                gp_Vec mf_ax;
                if (unit_vec3(static_cast<double>(mf.nx), static_cast<double>(mf.ny), static_cast<double>(mf.nz), mf_ax)) {
                    const gp_Vec s_ax(fd.tor.Axis().Direction());
                    if (std::abs(mf_ax.Dot(s_ax)) < 0.995) {
                        return fail(
                            ufid,
                            "Pre-Solve-Konsistenzfehler: Torusachse von Face #" + std::to_string(ufid) +
                                " stimmt nicht mit BrepSolid ueberein.");
                    }
                }
            } else {
                fd.raw_surf = BRep_Tool::Surface(fd.face, fd.surf_loc);
                fd.has_surf_loc = !fd.surf_loc.IsIdentity();
                if (fd.has_surf_loc) {
                    fd.surf_loc_inv = fd.surf_loc.Transformation().Inverted();
                }
                if (!fd.raw_surf.IsNull()) {
                    fd.sas = new ShapeAnalysis_Surface(fd.raw_surf);
                }
            }

            if (fd.surface_type == 1 || fd.surface_type == 2 || fd.surface_type == 3) {
                fd.u_periodic = true;
                fd.u_period = 2.0 * M_PI;
            } else if (fd.surface_type == 4) {
                fd.u_periodic = true;
                fd.u_period = 2.0 * M_PI;
                fd.v_periodic = true;
                fd.v_period = 2.0 * M_PI;
            } else if (fd.surface_type >= 5) {
                if (surf.IsUPeriodic()) {
                    const double up = surf.UPeriod();
                    if (std::isfinite(up) && up > 1e-9) {
                        fd.u_periodic = true;
                        fd.u_period = up;
                    }
                }
                if (surf.IsVPeriodic()) {
                    const double vp = surf.VPeriod();
                    if (std::isfinite(vp) && vp > 1e-9) {
                        fd.v_periodic = true;
                        fd.v_period = vp;
                    }
                }
            }
        }

        auto ensure_planar_fast = [&](FaceVerifyData& fd) -> bool {
            if (fd.planar_fast_checked) {
                return fd.planar_fast_valid;
            }
            fd.planar_fast_checked = true;
            if (fd.surface_type != 0) {
                return false;
            }
            try {
                bool ok = true;
                size_t wire_count = 0;
                for (TopExp_Explorer wexp(fd.face, TopAbs_WIRE); wexp.More() && ok; wexp.Next()) {
                    ++wire_count;
                    const TopoDS_Wire& wire = TopoDS::Wire(wexp.Current());
                    std::vector<FaceVerifyData::PlanarSeg2d> segs;
                    size_t circle_edges = 0;
                    size_t line_edges = 0;
                    for (TopExp_Explorer eexp(wire, TopAbs_EDGE); eexp.More() && ok; eexp.Next()) {
                        const TopoDS_Edge& te = TopoDS::Edge(eexp.Current());
                        if (BRep_Tool::Degenerated(te)) {
                            continue;
                        }
                        BRepAdaptor_Curve ac(te);
                        const double pf = ac.FirstParameter();
                        const double pl = ac.LastParameter();
                        if (!std::isfinite(pf) || !std::isfinite(pl)) {
                            ok = false;
                            break;
                        }
                        const GeomAbs_CurveType ct = ac.GetType();
                        if (ct == GeomAbs_Circle) {
                            const double span = std::abs(pl - pf);
                            if (span < 2.0 * M_PI - 1e-4) {
                                ok = false;
                                break;
                            }
                            const gp_Circ c = ac.Circle();
                            double cu = 0.0, cv = 0.0;
                            ElSLib::Parameters(fd.pln, c.Location(), cu, cv);
                            if (!std::isfinite(cu) || !std::isfinite(cv) || !std::isfinite(c.Radius()) || c.Radius() <= 1e-9) {
                                ok = false;
                                break;
                            }
                            fd.planar_circles.push_back({cu, cv, c.Radius()});
                            ++circle_edges;
                        } else if (ct == GeomAbs_Line) {
                            const gp_Pnt p0 = ac.Value(pf);
                            const gp_Pnt p1 = ac.Value(pl);
                            double u0 = 0.0, v0 = 0.0, u1 = 0.0, v1 = 0.0;
                            ElSLib::Parameters(fd.pln, p0, u0, v0);
                            ElSLib::Parameters(fd.pln, p1, u1, v1);
                            if (!std::isfinite(u0) || !std::isfinite(v0) || !std::isfinite(u1) || !std::isfinite(v1)) {
                                ok = false;
                                break;
                            }
                            segs.push_back({u0, v0, u1, v1});
                            ++line_edges;
                        } else {
                            ok = false;
                            break;
                        }
                    }
                    if (!ok) break;
                    if (circle_edges > 0 && line_edges > 0) {
                        ok = false;
                        break;
                    }
                    if (line_edges > 0) {
                        if (line_edges < 3) {
                            ok = false;
                            break;
                        }
                        fd.planar_poly_loops.push_back(std::move(segs));
                    } else if (circle_edges != 1) {
                        ok = false;
                        break;
                    }
                }
                fd.planar_fast_valid = ok && wire_count > 0;
                if (!fd.planar_fast_valid) {
                    fd.planar_circles.clear();
                    fd.planar_poly_loops.clear();
                }
            } catch (const Standard_Failure&) {
                fd.planar_fast_valid = false;
                fd.planar_circles.clear();
                fd.planar_poly_loops.clear();
            }
            return fd.planar_fast_valid;
        };

        // Returns: 1 = strictly ON/IN trimmed planar face, 0 = outside trimmed planar face
        auto classify_planar_fast = [&](const FaceVerifyData& fd, double u, double v, double tol) -> int {
            int parity = 0;
            for (const auto& c : fd.planar_circles) {
                const double du = u - c.cu;
                const double dv = v - c.cv;
                const double dist = std::sqrt(du * du + dv * dv);
                if (std::abs(dist - c.r) <= tol) {
                    return 1; // ON circle boundary within tolerance
                }
                if (dist < c.r) {
                    parity ^= 1;
                }
            }
            const double tol2 = tol * tol;
            for (const auto& loop : fd.planar_poly_loops) {
                int loop_cross = 0;
                for (const auto& s : loop) {
                    // Exact point-to-segment distance squared
                    const double dx = s.u1 - s.u0;
                    const double dy = s.v1 - s.v0;
                    const double l2 = dx * dx + dy * dy;
                    double t = 0.0;
                    if (l2 > 1e-24) {
                        t = std::clamp(((u - s.u0) * dx + (v - s.v0) * dy) / l2, 0.0, 1.0);
                    }
                    const double qu = s.u0 + t * dx;
                    const double qv = s.v0 + t * dy;
                    const double d2 = (u - qu) * (u - qu) + (v - qv) * (v - qv);
                    if (d2 <= tol2) {
                        return 1; // ON polygon edge within tolerance
                    }
                    // Standard half-open horizontal ray crossing (+u direction)
                    if (((s.v0 > v) != (s.v1 > v)) &&
                        (u < (s.u1 - s.u0) * (v - s.v0) / (s.v1 - s.v0) + s.u0)) {
                        loop_cross ^= 1;
                    }
                }
                parity ^= loop_cross;
            }
            return parity;
        };

        auto ensure_cyl_band = [&](FaceVerifyData& fd) -> bool {
            if (fd.cyl_band_checked) {
                return fd.cyl_band_valid;
            }
            fd.cyl_band_checked = true;
            if (fd.surface_type != 1) {
                return false;
            }
            try {
                double umin = 0.0, umax = 0.0, vmin = 0.0, vmax = 0.0;
                BRepTools::UVBounds(fd.face, umin, umax, vmin, vmax);
                if (!std::isfinite(umin) || !std::isfinite(umax) || !std::isfinite(vmin) || !std::isfinite(vmax) ||
                    (umax - umin) < 2.0 * M_PI - 1e-4 || vmax <= vmin + 1e-9) {
                    return false;
                }
                const gp_Vec ax(fd.cyl.Axis().Direction());
                const gp_Pnt loc = fd.cyl.Location();
                const double r = fd.cyl.Radius();
                int circ_at_min = 0;
                int circ_at_max = 0;
                bool ok = true;
                for (TopExp_Explorer eexp(fd.face, TopAbs_EDGE); eexp.More() && ok; eexp.Next()) {
                    const TopoDS_Edge& te = TopoDS::Edge(eexp.Current());
                    if (BRep_Tool::Degenerated(te)) {
                        continue;
                    }
                    BRepAdaptor_Curve ac(te);
                    const double pf = ac.FirstParameter();
                    const double pl = ac.LastParameter();
                    if (!std::isfinite(pf) || !std::isfinite(pl)) {
                        ok = false;
                        break;
                    }
                    const GeomAbs_CurveType ct = ac.GetType();
                    if (ct == GeomAbs_Circle) {
                        const gp_Circ c = ac.Circle();
                        const double span = std::abs(pl - pf);
                        if (span < 2.0 * M_PI - 1e-4 ||
                            std::abs(c.Radius() - r) > std::max(1e-3 * r, 1e-3) ||
                            std::abs(gp_Vec(c.Axis().Direction()).Dot(ax)) < 0.9999) {
                            ok = false;
                            break;
                        }
                        const gp_Vec rel(loc, c.Location());
                        const double v_c = rel.Dot(ax);
                        const gp_Vec perp = rel - ax * v_c;
                        if (perp.Magnitude() > std::max(1e-3 * r, 1e-3)) {
                            ok = false;
                            break;
                        }
                        if (std::abs(v_c - vmin) <= 1e-3) {
                            ++circ_at_min;
                        } else if (std::abs(v_c - vmax) <= 1e-3) {
                            ++circ_at_max;
                        } else {
                            ok = false;
                            break;
                        }
                    } else if (ct == GeomAbs_Line) {
                        const gp_Vec ldir(ac.Line().Direction());
                        if (std::abs(ldir.Dot(ax)) < 0.9999) {
                            ok = false;
                            break;
                        }
                    } else {
                        ok = false;
                        break;
                    }
                }
                if (ok && circ_at_min >= 1 && circ_at_max >= 1) {
                    fd.cyl_vmin = vmin;
                    fd.cyl_vmax = vmax;
                    fd.cyl_band_valid = true;
                }
            } catch (const Standard_Failure&) {
                fd.cyl_band_valid = false;
            }
            return fd.cyl_band_valid;
        };

        auto ensure_fclass = [&](FaceVerifyData& fd) -> BRepTopAdaptor_FClass2d* {
            if (!fd.fclass_attempted) {
                fd.fclass_attempted = true;
                try {
                    double uv_tol = Precision::PConfusion();
                    if (fd.surface_type == 0) {
                        uv_tol = std::clamp(fd.eff_vertex_tol * 0.5, Precision::PConfusion(), 1e-2);
                    } else if (fd.surface_type == 1) {
                        const double r = std::max(fd.cyl.Radius(), 1.0);
                        uv_tol = std::clamp(
                            std::min(fd.eff_vertex_tol * 0.5, (fd.eff_vertex_tol * 0.5) / r),
                            Precision::PConfusion(),
                            1e-3);
                    }
                    fd.fclass = std::make_unique<BRepTopAdaptor_FClass2d>(fd.face, uv_tol);
                } catch (const Standard_Failure&) {
                    fd.fclass.reset();
                }
            }
            return fd.fclass.get();
        };

        auto ensure_fast_edges = [&](FaceVerifyData& fd) {
            if (fd.edges_extracted) {
                return;
            }
            fd.edges_extracted = true;
            fd.all_edges_fast = true;
            try {
                for (TopExp_Explorer eexp(fd.face, TopAbs_EDGE); eexp.More(); eexp.Next()) {
                    const TopoDS_Edge& te = TopoDS::Edge(eexp.Current());
                    if (BRep_Tool::Degenerated(te)) {
                        continue;
                    }
                    BRepAdaptor_Curve ac(te);
                    const double pf = ac.FirstParameter();
                    const double pl = ac.LastParameter();
                    if (!std::isfinite(pf) || !std::isfinite(pl)) {
                        fd.all_edges_fast = false;
                        continue;
                    }
                    const GeomAbs_CurveType ct = ac.GetType();
                    if (ct == GeomAbs_Line) {
                        FaceVerifyData::FastEdge fe{};
                        fe.kind = 1;
                        fe.first = std::min(pf, pl);
                        fe.last = std::max(pf, pl);
                        fe.lin = ac.Line();
                        fe.p0 = ElCLib::Value(fe.first, fe.lin);
                        fe.dir = gp_Vec(fe.lin.Direction());
                        fe.span = fe.last - fe.first;
                        fd.fast_edges.push_back(fe);
                    } else if (ct == GeomAbs_Circle) {
                        FaceVerifyData::FastEdge fe{};
                        fe.kind = 2;
                        fe.first = std::min(pf, pl);
                        fe.last = std::max(pf, pl);
                        fe.circ = ac.Circle();
                        fe.p0 = fe.circ.Location();
                        fe.dir = gp_Vec(fe.circ.Axis().Direction());
                        fe.span = fe.last - fe.first;
                        fe.radius = fe.circ.Radius();
                        fe.full_circle = (fe.span >= 2.0 * M_PI - 1e-6);
                        fd.fast_edges.push_back(fe);
                    } else {
                        fd.all_edges_fast = false;
                    }
                }
            } catch (const Standard_Failure&) {
                fd.all_edges_fast = false;
            }
        };

        auto fast_boundary_edge_dist = [&](FaceVerifyData& fd, const gp_Pnt& p, bool& exact_complete) -> double {
            ensure_fast_edges(fd);
            exact_complete = fd.all_edges_fast && !fd.fast_edges.empty();
            double best = std::numeric_limits<double>::infinity();
            for (const auto& fe : fd.fast_edges) {
                if (fe.kind == 1) {
                    double t = ElCLib::Parameter(fe.lin, p);
                    if (std::isfinite(t)) {
                        t = std::clamp(t, fe.first, fe.last);
                        const double d = p.Distance(ElCLib::Value(t, fe.lin));
                        if (std::isfinite(d) && d < best) best = d;
                    }
                } else if (fe.kind == 2) {
                    double t = ElCLib::Parameter(fe.circ, p);
                    if (std::isfinite(t)) {
                        const double span = fe.last - fe.first;
                        if (span >= 2.0 * M_PI - 1e-6) {
                            const double d = p.Distance(ElCLib::Value(t, fe.circ));
                            if (std::isfinite(d) && d < best) best = d;
                        } else {
                            // Map t into [first, first + 2*pi) and check clamped arc + both endpoints
                            double k = std::floor((t - fe.first) / (2.0 * M_PI));
                            double tw = t - k * (2.0 * M_PI);
                            if (tw <= fe.last) {
                                const double d = p.Distance(ElCLib::Value(tw, fe.circ));
                                if (std::isfinite(d) && d < best) best = d;
                            } else {
                                const double d0 = p.Distance(ElCLib::Value(fe.first, fe.circ));
                                const double d1 = p.Distance(ElCLib::Value(fe.last, fe.circ));
                                const double de = std::min(d0, d1);
                                if (std::isfinite(de) && de < best) best = de;
                            }
                        }
                    }
                }
            }
            return best;
        };

        auto exact_trimmed_face_dist = [](const TopoDS_Face& face, const gp_Pnt& p) -> double {
            try {
                const TopoDS_Vertex vtx = BRepBuilderAPI_MakeVertex(p);
                BRepExtrema_DistShapeShape ext(vtx, face);
                if (ext.IsDone() && ext.NbSolution() > 0) {
                    const double d = ext.Value();
                    if (std::isfinite(d) && d >= 0.0) {
                        return d;
                    }
                }
            } catch (const Standard_Failure&) {
            }
            return std::numeric_limits<double>::infinity();
        };

        auto check_point_on_face = [&](
            FaceVerifyData& fd,
            const gp_Pnt& p,
            double tol,
            bool require_trim,
            double& out_dist,
            gp_Vec& out_normal,
            bool& have_normal,
            double* out_u = nullptr,
            double* out_v = nullptr,
            bool* out_have_uv = nullptr) -> bool {
            have_normal = false;
            out_dist = std::numeric_limits<double>::infinity();
            if (out_have_uv != nullptr) {
                *out_have_uv = false;
            }

            if (fd.has_bbox) {
                const double pad = tol + fd.face_tol + 1e-5;
                if (p.X() < fd.bmin_x - pad || p.X() > fd.bmax_x + pad ||
                    p.Y() < fd.bmin_y - pad || p.Y() > fd.bmax_y + pad ||
                    p.Z() < fd.bmin_z - pad || p.Z() > fd.bmax_z + pad) {
                    return false;
                }
            }

            double u = 0.0, v = 0.0;
            bool have_uv = false;
            double d_surf = std::numeric_limits<double>::infinity();

            if (fd.surface_type == 0) {
                const gp_Vec rel(fd.pln.Location(), p);
                d_surf = std::abs(rel.Dot(fd.plane_normal));
                ElSLib::Parameters(fd.pln, p, u, v);
                have_uv = std::isfinite(u) && std::isfinite(v);
                out_normal = fd.plane_normal;
                have_normal = true;
            } else if (fd.surface_type == 1) {
                ElSLib::Parameters(fd.cyl, p, u, v);
                if (std::isfinite(u) && std::isfinite(v)) {
                    gp_Pnt q;
                    gp_Vec du, dv;
                    ElSLib::D1(u, v, fd.cyl, q, du, dv);
                    d_surf = p.Distance(q);
                    have_uv = true;
                    gp_Vec n = du.Crossed(dv);
                    if (fd.reversed) n.Reverse();
                    const double mag = n.Magnitude();
                    if (std::isfinite(mag) && mag > 1e-12) {
                        out_normal = n * (1.0 / mag);
                        have_normal = true;
                    }
                }
            } else if (fd.surface_type == 2) {
                ElSLib::Parameters(fd.cone, p, u, v);
                if (std::isfinite(u) && std::isfinite(v)) {
                    gp_Pnt q;
                    gp_Vec du, dv;
                    ElSLib::D1(u, v, fd.cone, q, du, dv);
                    d_surf = p.Distance(q);
                    have_uv = true;
                    gp_Vec n = du.Crossed(dv);
                    if (fd.reversed) n.Reverse();
                    const double mag = n.Magnitude();
                    if (std::isfinite(mag) && mag > 1e-12) {
                        out_normal = n * (1.0 / mag);
                        have_normal = true;
                    }
                }
            } else if (fd.surface_type == 3) {
                ElSLib::Parameters(fd.sph, p, u, v);
                if (std::isfinite(u) && std::isfinite(v)) {
                    gp_Pnt q;
                    gp_Vec du, dv;
                    ElSLib::D1(u, v, fd.sph, q, du, dv);
                    d_surf = p.Distance(q);
                    have_uv = true;
                    gp_Vec n = du.Crossed(dv);
                    if (fd.reversed) n.Reverse();
                    const double mag = n.Magnitude();
                    if (std::isfinite(mag) && mag > 1e-12) {
                        out_normal = n * (1.0 / mag);
                        have_normal = true;
                    }
                }
            } else if (fd.surface_type == 4) {
                ElSLib::Parameters(fd.tor, p, u, v);
                if (std::isfinite(u) && std::isfinite(v)) {
                    gp_Pnt q;
                    gp_Vec du, dv;
                    ElSLib::D1(u, v, fd.tor, q, du, dv);
                    d_surf = p.Distance(q);
                    have_uv = true;
                    gp_Vec n = du.Crossed(dv);
                    if (fd.reversed) n.Reverse();
                    const double mag = n.Magnitude();
                    if (std::isfinite(mag) && mag > 1e-12) {
                        out_normal = n * (1.0 / mag);
                        have_normal = true;
                    }
                }
            } else if (!fd.sas.IsNull()) {
                try {
                    const gp_Pnt p_local = fd.has_surf_loc ? p.Transformed(fd.surf_loc_inv) : p;
                    const gp_Pnt2d uv = fd.sas->ValueOfUV(p_local, std::max(tol * 0.05, 1e-7));
                    if (std::isfinite(uv.X()) && std::isfinite(uv.Y())) {
                        u = uv.X();
                        v = uv.Y();
                        gp_Pnt q_local;
                        gp_Vec du_local, dv_local;
                        fd.raw_surf->D1(u, v, q_local, du_local, dv_local);
                        const gp_Pnt q = fd.has_surf_loc ? q_local.Transformed(fd.surf_loc.Transformation()) : q_local;
                        d_surf = p.Distance(q);
                        have_uv = true;
                        gp_Vec n = du_local.Crossed(dv_local);
                        if (fd.has_surf_loc) {
                            n.Transform(fd.surf_loc.Transformation());
                        }
                        if (fd.reversed) n.Reverse();
                        const double mag = n.Magnitude();
                        if (std::isfinite(mag) && mag > 1e-12) {
                            out_normal = n * (1.0 / mag);
                            have_normal = true;
                        }
                    }
                } catch (const Standard_Failure&) {
                    have_uv = false;
                }
            }

            if (have_uv && out_have_uv != nullptr) {
                *out_have_uv = true;
                if (out_u != nullptr) *out_u = u;
                if (out_v != nullptr) *out_v = v;
            }

            if (!std::isfinite(d_surf) || d_surf > tol) {
                // For Plane/Cylinder/Sphere, ElSLib distance is globally exact lower bound -> immediate fail!
                // For Cone/Torus/BSpline/Other, double-check with exact trimmed BRepExtrema before rejecting.
                if (fd.surface_type == 0 || fd.surface_type == 1 || fd.surface_type == 3) {
                    out_dist = d_surf;
                    return false;
                }
                const double d_exact = exact_trimmed_face_dist(fd.face, p);
                out_dist = d_exact;
                return std::isfinite(d_exact) && d_exact <= tol;
            }

            if (!require_trim) {
                out_dist = d_surf;
                return true;
            }

            // Verify (u, v) lies inside or on the trimmed boundary of face `fid`
            if (have_uv) {
                if (fd.surface_type == 0 && ensure_planar_fast(fd)) {
                    if (classify_planar_fast(fd, u, v, tol) != 0) {
                        out_dist = d_surf;
                        return true;
                    }
                    // On fast-classifier rejection, double-check exact trimmed face distance before failing
                    const double d_exact = exact_trimmed_face_dist(fd.face, p);
                    out_dist = std::max(d_surf, d_exact);
                    return std::isfinite(d_exact) && d_exact <= tol;
                }
                if (fd.surface_type == 1 && ensure_cyl_band(fd)) {
                    if (v >= fd.cyl_vmin - tol && v <= fd.cyl_vmax + tol) {
                        out_dist = d_surf;
                        return true;
                    }
                    const double d_exact = exact_trimmed_face_dist(fd.face, p);
                    out_dist = std::max(d_surf, d_exact);
                    return std::isfinite(d_exact) && d_exact <= tol;
                }
            }

            bool inside_trim = false;
            if (have_uv) {
                if (BRepTopAdaptor_FClass2d* fcls = ensure_fclass(fd)) {
                    try {
                        const TopAbs_State st = fcls->Perform(gp_Pnt2d(u, v), Standard_True);
                        inside_trim = (st == TopAbs_IN || st == TopAbs_ON);
                    } catch (const Standard_Failure&) {
                        inside_trim = false;
                    }
                }
            }
            if (inside_trim) {
                out_dist = d_surf;
                return true;
            }

            // Boundary/seam quantization fallback: check exact closed-form Line/Circle boundary
            // edges of THIS face first (nanoseconds!), falling back to exact BRepExtrema ONLY for
            // non-elementary edges or when no elementary edge is within `tol` (NEVER checks other faces!).
            bool edges_complete = false;
            const double d_edge = fast_boundary_edge_dist(fd, p, edges_complete);
            if (std::isfinite(d_edge) && d_edge <= tol && (edges_complete || d_edge <= 1e-3)) {
                out_dist = std::max(d_surf, d_edge);
                return true;
            }
            if (edges_complete && fd.surface_type <= 4) {
                out_dist = std::max(d_surf, d_edge);
                return false;
            }
            const double d_exact = exact_trimmed_face_dist(fd.face, p);
            out_dist = std::max(d_surf, d_exact);
            return std::isfinite(d_exact) && d_exact <= tol;
        };

        // 2. EXHAUSTIVE EVERY-VERTEX verification (ALL 0..n_verts, ZERO sampling!)
        //    Also cache exact natural 2D (u, v) per vertex for single-sheet 2D coverage checks.
        std::vector<double> vert_u(n_verts, 0.0);
        std::vector<double> vert_v(n_verts, 0.0);
        std::vector<uint8_t> vert_has_uv(n_verts, 0);
        for (size_t vi = 0; vi < n_verts; ++vi) {
            const uint32_t fid = vert_face_ids[vi];
            if (fid == 0 || fid > static_cast<uint32_t>(n_faces)) {
                return fail(
                    fid,
                    "Pre-Solve-Konsistenzfehler: Ungueltige vert_face_id " + std::to_string(fid) +
                        " bei Vertex #" + std::to_string(vi) + ".");
            }
            const double px = world_xyz[vi * 3];
            const double py = world_xyz[vi * 3 + 1];
            const double pz = world_xyz[vi * 3 + 2];
            if (!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(pz)) {
                return fail(fid, "Pre-Solve-Konsistenzfehler: Nicht-endliche Vertex-Koordinate bei Vertex #" + std::to_string(vi) + ".");
            }
            FaceVerifyData& fd = faces[static_cast<size_t>(fid)];
            double dist = 0.0;
            gp_Vec surf_n;
            bool have_n = false;
            double vu = 0.0, vv = 0.0;
            bool v_has_uv = false;
            if (!check_point_on_face(
                    fd,
                    gp_Pnt(px, py, pz),
                    fd.eff_vertex_tol,
                    true,
                    dist,
                    surf_n,
                    have_n,
                    &vu,
                    &vv,
                    &v_has_uv)) {
                return fail(
                    fid,
                    "Pre-Solve-Konsistenzfehler: RenderMesh-Vertex #" + std::to_string(vi) +
                        " auf Face #" + std::to_string(fid) + " weicht um " +
                        std::to_string(dist) + " mm (> " + std::to_string(fd.eff_vertex_tol) +
                        " mm) oder ausserhalb der Trimmgrenze vom BrepSolid ab.");
            }
            if (v_has_uv && std::isfinite(vu) && std::isfinite(vv)) {
                vert_u[vi] = vu;
                vert_v[vi] = vv;
                vert_has_uv[vi] = 1;
            }
            if (std::isfinite(dist) && dist > out.max_vertex_error_mm) {
                out.max_vertex_error_mm = dist;
            }
            out.checked_vertices += 1;
        }

        // 3. EXHAUSTIVE EVERY-TRIANGLE connectivity, orientation, interior/trim, and area check (ALL 0..n_tris!)
        std::vector<double> tri_areas(n_tris, 0.0);
        for (size_t ti = 0; ti < n_tris; ++ti) {
            const uint32_t i0 = indices[ti * 3];
            const uint32_t i1 = indices[ti * 3 + 1];
            const uint32_t i2 = indices[ti * 3 + 2];
            if (i0 >= n_verts || i1 >= n_verts || i2 >= n_verts) {
                return fail(0, "Pre-Solve-Konsistenzfehler: Dreiecksindex ausserhalb der Vertex-Grenzen bei Dreieck #" + std::to_string(ti) + ".");
            }
            if (i0 == i1 || i1 == i2 || i2 == i0) {
                return fail(
                    vert_face_ids[i0],
                    "Pre-Solve-Konsistenzfehler: Degeneriertes Dreieck #" + std::to_string(ti) +
                        " mit doppeltem Vertex-Index.");
            }
            const uint32_t f0 = vert_face_ids[i0];
            const uint32_t f1 = vert_face_ids[i1];
            const uint32_t f2 = vert_face_ids[i2];
            if (f0 == 0 || f0 > static_cast<uint32_t>(n_faces) ||
                f1 == 0 || f1 > static_cast<uint32_t>(n_faces) ||
                f2 == 0 || f2 > static_cast<uint32_t>(n_faces)) {
                return fail(f0, "Pre-Solve-Konsistenzfehler: Ungueltige vert_face_id in Dreieck #" + std::to_string(ti) + ".");
            }
            if (f0 != f1 || f1 != f2) {
                return fail(
                    f0,
                    "Pre-Solve-Konsistenzfehler: Korrupte Dreieck-Konnektivitaet bei Dreieck #" +
                        std::to_string(ti) + " (vert_face_ids=[" + std::to_string(f0) + ", " +
                        std::to_string(f1) + ", " + std::to_string(f2) + "] gehoeren nicht zur selben Face).");
            }

            FaceVerifyData& fd = faces[static_cast<size_t>(f0)];
            fd.tri_indices.push_back(static_cast<uint32_t>(ti));
            const gp_Pnt p0(world_xyz[i0 * 3], world_xyz[i0 * 3 + 1], world_xyz[i0 * 3 + 2]);
            const gp_Pnt p1(world_xyz[i1 * 3], world_xyz[i1 * 3 + 1], world_xyz[i1 * 3 + 2]);
            const gp_Pnt p2(world_xyz[i2 * 3], world_xyz[i2 * 3 + 1], world_xyz[i2 * 3 + 2]);

            const gp_Vec e1(p0, p1);
            const gp_Vec e2(p0, p2);
            const gp_Vec cr = e1.Crossed(e2);
            const double area2 = cr.Magnitude();
            const double tri_area = 0.5 * area2;

            fd.tri_count += 1;
            if (std::isfinite(tri_area) && tri_area > 0.0) {
                tri_areas[ti] = tri_area;
                fd.tri_area_sum += tri_area;
                const double cx = (p0.X() + p1.X() + p2.X()) / 3.0;
                const double cy = (p0.Y() + p1.Y() + p2.Y()) / 3.0;
                const double cz = (p0.Z() + p1.Z() + p2.Z()) / 3.0;
                fd.wc_x += tri_area * cx;
                fd.wc_y += tri_area * cy;
                fd.wc_z += tri_area * cz;

                const double max_edge = std::max({p0.Distance(p1), p1.Distance(p2), p2.Distance(p0)});
                if (std::isfinite(max_edge) && max_edge > fd.max_tri_edge_mm) {
                    fd.max_tri_edge_mm = max_edge;
                }
                if (tri_area > 1e-12 && max_edge > 1e-9) {
                    const double altitude = area2 / max_edge;
                    const gp_Vec tri_n = cr * (1.0 / area2);
                    const gp_Pnt c_pt(cx, cy, cz);

                    if (fd.is_planar) {
                        if (altitude > 1e-3) {
                            const double ndot = tri_n.Dot(fd.plane_normal);
                            if (!std::isfinite(ndot) || ndot < 0.90) {
                                return fail(
                                    f0,
                                    "Pre-Solve-Konsistenzfehler: Dreiecksnormale #" + std::to_string(ti) +
                                        " auf planarer Face #" + std::to_string(f0) +
                                        " weicht von BrepSolid-Normale ab (dot=" + std::to_string(ndot) + ").");
                            }
                        }
                        // Verify planar triangle centroid lies inside trimmed face (catches hole-bridging triangles!)
                        double cdist = 0.0;
                        gp_Vec cn;
                        bool chn = false;
                        if (!check_point_on_face(fd, c_pt, fd.eff_vertex_tol, true, cdist, cn, chn)) {
                            return fail(
                                f0,
                                "Pre-Solve-Konsistenzfehler: Dreiecksschwerpunkt #" + std::to_string(ti) +
                                    " auf planarer Face #" + std::to_string(f0) +
                                    " liegt ausserhalb der getrimmten B-Rep-Face (dist=" + std::to_string(cdist) + " mm).");
                        }
                    } else {
                        // Curved surface: verify sag-bounded centroid lies on & within trimmed face `f0`
                        // AND verify triangle winding does not invert the analytical outward surface normal.
                        double sag_tol = std::max(fd.eff_vertex_tol, 0.35 * max_edge);
                        if (fd.surface_type == 1 && fd.cyl.Radius() > 1e-6) {
                            const double exact_sag = (max_edge * max_edge) / (8.0 * fd.cyl.Radius());
                            sag_tol = std::max(fd.eff_vertex_tol, std::min(0.35 * max_edge, 2.0 * exact_sag + fd.eff_vertex_tol));
                        } else if (fd.surface_type == 3 && fd.sph.Radius() > 1e-6) {
                            const double exact_sag = (max_edge * max_edge) / (8.0 * fd.sph.Radius());
                            sag_tol = std::max(fd.eff_vertex_tol, std::min(0.35 * max_edge, 2.0 * exact_sag + fd.eff_vertex_tol));
                        }
                        double cdist = 0.0;
                        gp_Vec surf_n;
                        bool have_n = false;
                        if (!check_point_on_face(fd, c_pt, sag_tol, true, cdist, surf_n, have_n)) {
                            return fail(
                                f0,
                                "Pre-Solve-Konsistenzfehler: Gekruemmtes Dreieck #" + std::to_string(ti) +
                                    " auf Face #" + std::to_string(f0) +
                                    " weicht vom BrepSolid ab oder liegt ausserhalb der Trimmgrenze (dist=" +
                                    std::to_string(cdist) + " mm, tol=" + std::to_string(sag_tol) + " mm).");
                        }
                        if (have_n && altitude > 1e-2) {
                            const double ndot = tri_n.Dot(surf_n);
                            if (!std::isfinite(ndot) || ndot < 0.15) {
                                return fail(
                                    f0,
                                    "Pre-Solve-Konsistenzfehler: Gekruemmtes Dreieck #" + std::to_string(ti) +
                                        " auf Face #" + std::to_string(f0) +
                                        " hat invertierte/ungueltige Orientierung (dot=" + std::to_string(ndot) + ").");
                            }
                        }
                    }
                }
            }
            out.checked_triangles += 1;
        }

        // Helper for periodic angle/parameter unwrapping into [ref - period/2, ref + period/2]
        auto unwrap_near = [](double val, double ref, double period) -> double {
            const double d = val - ref;
            return ref + (d - period * std::round(d / period));
        };

        struct PosKey3d {
            int64_t x = 0;
            int64_t y = 0;
            int64_t z = 0;
            bool operator<(const PosKey3d& o) const {
                if (x != o.x) return x < o.x;
                if (y != o.y) return y < o.y;
                return z < o.z;
            }
            bool operator==(const PosKey3d& o) const {
                return x == o.x && y == o.y && z == o.z;
            }
            bool operator!=(const PosKey3d& o) const {
                return !(*this == o);
            }
        };

        struct Tri2d {
            double u0 = 0.0, v0 = 0.0;
            double u1 = 0.0, v1 = 0.0;
            double u2 = 0.0, v2 = 0.0;
            double umin = 0.0, umax = 0.0;
            double vmin = 0.0, vmax = 0.0;
            double uc = 0.0, vc = 0.0;
            double inv_area2 = 0.0;
            double abs_area2 = 0.0;
            uint32_t orig_ti = 0;
        };

        // 4. EXHAUSTIVE EVERY-FACE triangle coverage, single-sheet manifold topology,
        //    exact 2D triangle-triangle non-overlap, planar boundary edge-chain / exact
        //    polygonal area conservation, and deterministic interior domain coverage check
        //    (ALL 1..=n_faces!).
        //
        //    Mathematical guarantees & documented boundaries for cold external meshes:
        //    (a) Degenerate-face exemption ONLY applies to truly degenerate OCCT faces
        //        (area <= 1e-12 mm^2, all edges BRep_Tool::Degenerated, or UV bbox area <= 1e-18).
        //        Every genuine positive-area micro-face (> 1e-12 mm^2) MUST have valid triangles.
        //    (b) Per-face edge topology enforces single-sheet 2-manifoldness in BOTH vertex-index
        //        space AND 1e-7 mm quantized 3D position space (<= 1 per directed half-edge,
        //        <= 2 per undirected edge).
        //    (c) Exact 2D triangle-triangle non-overlap via Sutherland-Hodgman convex clipping
        //        over all grid-adjacent candidate pairs in periodic-unwrapped natural 2D (u, v)
        //        space (with local origin shift for full 53-bit f64 precision at 750 m floating
        //        origin). Rejects genuine positive-area overlaps at ANY scale — including narrow
        //        edge-overlap strips and near-slivers (altitude < 1e-3 mm) where fixed barycentric
        //        probes and finite UV grids miss.
        //    (d) For planar faces: unmatched 3D boundary half-edges MUST lie on B-Rep boundary
        //        wires (endpoints within vertex/face tol; midpoint within exact Line or Circle
        //        chordal sag bound), closing ALL interior holes of ANY size on planar faces.
        //        For pure polygonal planar faces (all Line edges), zero-overlap + boundary
        //        containment + tight area conservation proves complete planar coverage up to
        //        quantization/1e-9 slack.
        //    (e) A 13x13 prime stratified offset grid across each face's 2D UV domain tests
        //        strictly-interior B-Rep sample points (inset from curved boundary edges by
        //        chordal sag margin): inclusive_hits == 0 rejects uncovered regions; strict_hits >= 2
        //        rejects overlaps.
        //    (f) Honest residual boundary (cold external on CURVED faces ONLY): on curved faces
        //        with arbitrary triangulation chordal sag and ZERO overlapping triangles, finite
        //        cold checks CANNOT mathematically prove 100% absence of tiny sub-grid holes
        //        (< 1/13 UV span and within curved area tolerance). Release-grade certification
        //        MUST require MeshProvenanceTrust::AuthoritativeCoupled (cryptographic SHA-256).
        (void)total_brep_area;
        constexpr double kDegenerateFaceAreaMm2Check = 1e-12;
        constexpr double kStrictBaryEps = 1e-3;
        constexpr double kOuterBaryEps = 1e-3;
        constexpr int kDomainGridN = 13;

        struct PlanarHalfEdgeRef {
            PosKey3d lo;
            PosKey3d hi;
            uint32_t va = 0;
            uint32_t vb = 0;
            bool forward = true;
            bool operator<(const PlanarHalfEdgeRef& o) const {
                if (lo < o.lo) return true;
                if (o.lo < lo) return false;
                if (hi < o.hi) return true;
                if (o.hi < hi) return false;
                return forward < o.forward;
            }
        };

        auto dist_point_to_fast_edge = [](const FaceVerifyData::FastEdge& fe, const gp_Pnt& p) -> double {
            if (fe.kind == 1) {
                const double dx = p.X() - fe.p0.X();
                const double dy = p.Y() - fe.p0.Y();
                const double dz = p.Z() - fe.p0.Z();
                const double t = std::clamp(
                    dx * fe.dir.X() + dy * fe.dir.Y() + dz * fe.dir.Z(),
                    0.0,
                    fe.span);
                const double rx = dx - t * fe.dir.X();
                const double ry = dy - t * fe.dir.Y();
                const double rz = dz - t * fe.dir.Z();
                return std::sqrt(rx * rx + ry * ry + rz * rz);
            }
            if (fe.kind == 2) {
                const double dx = p.X() - fe.p0.X();
                const double dy = p.Y() - fe.p0.Y();
                const double dz = p.Z() - fe.p0.Z();
                const double ax_proj = dx * fe.dir.X() + dy * fe.dir.Y() + dz * fe.dir.Z();
                const double sq_tot = dx * dx + dy * dy + dz * dz;
                const double r_xy = std::sqrt(std::max(0.0, sq_tot - ax_proj * ax_proj));
                const double d_full = std::hypot(r_xy - fe.radius, ax_proj);
                if (fe.full_circle) {
                    return d_full;
                }
                double t = ElCLib::Parameter(fe.circ, p);
                if (!std::isfinite(t)) {
                    return std::numeric_limits<double>::infinity();
                }
                const double k = std::floor((t - fe.first) / (2.0 * M_PI));
                const double tw = t - k * (2.0 * M_PI);
                if (tw <= fe.last) {
                    return d_full;
                }
                return std::min(
                    p.Distance(ElCLib::Value(fe.first, fe.circ)),
                    p.Distance(ElCLib::Value(fe.last, fe.circ)));
            }
            return std::numeric_limits<double>::infinity();
        };

        auto dist_to_face_boundary_edges = [&](
            FaceVerifyData& fd,
            const gp_Pnt& p,
            double fast_accept_tol,
            uint8_t& out_nearest_kind,
            double& out_nearest_circle_r) -> double {
            ensure_fast_edges(fd);
            out_nearest_kind = 0;
            out_nearest_circle_r = 0.0;
            double best = std::numeric_limits<double>::infinity();
            for (const auto& fe : fd.fast_edges) {
                if (fe.kind == 2) {
                    // Quick exact lower-bound reject for circles before arc wrap check
                    const double dx = p.X() - fe.p0.X();
                    const double dy = p.Y() - fe.p0.Y();
                    const double dz = p.Z() - fe.p0.Z();
                    const double dist_c = std::sqrt(dx * dx + dy * dy + dz * dz);
                    if (std::abs(dist_c - fe.radius) >= best) {
                        continue;
                    }
                }
                const double d = dist_point_to_fast_edge(fe, p);
                if (std::isfinite(d) && d < best) {
                    best = d;
                    out_nearest_kind = fe.kind;
                    out_nearest_circle_r = (fe.kind == 2) ? fe.radius : 0.0;
                }
            }
            if (!fd.all_edges_fast && (!std::isfinite(best) || best > fast_accept_tol)) {
                try {
                    const TopoDS_Vertex vtx = BRepBuilderAPI_MakeVertex(p);
                    for (TopExp_Explorer eexp(fd.face, TopAbs_EDGE); eexp.More(); eexp.Next()) {
                        const TopoDS_Edge& te = TopoDS::Edge(eexp.Current());
                        if (BRep_Tool::Degenerated(te)) {
                            continue;
                        }
                        BRepAdaptor_Curve ac(te);
                        const GeomAbs_CurveType ct = ac.GetType();
                        if (ct == GeomAbs_Line || ct == GeomAbs_Circle) {
                            continue;
                        }
                        BRepExtrema_DistShapeShape ext(vtx, te);
                        if (ext.IsDone() && ext.NbSolution() > 0) {
                            const double d = ext.Value();
                            if (std::isfinite(d) && d >= 0.0 && d < best) {
                                best = d;
                                out_nearest_kind = 3; // non-elementary curved edge
                                out_nearest_circle_r = 0.0;
                            }
                        }
                    }
                } catch (const Standard_Failure&) {
                }
            }
            return best;
        };

        for (int fi = 1; fi <= n_faces; ++fi) {
            const uint32_t ufid = static_cast<uint32_t>(fi);
            FaceVerifyData& fd = faces[static_cast<size_t>(fi)];
            out.checked_faces += 1;

            if (fd.is_degenerate_face) {
                continue;
            }

            if (fd.tri_count == 0 || fd.tri_area_sum <= kDegenerateFaceAreaMm2Check) {
                return fail(
                    ufid,
                    "Pre-Solve-Konsistenzfehler: Nicht-degenerierte B-Rep Face #" + std::to_string(ufid) +
                        " (Flaeche " + std::to_string(fd.brep_area) +
                        " mm^2) besitzt keine gueltigen Dreiecke im RenderMesh (tri_count=" +
                        std::to_string(fd.tri_count) + ", tri_area=" +
                        std::to_string(fd.tri_area_sum) + " mm^2).");
            }

            const double rel_err = std::abs(fd.tri_area_sum - fd.brep_area) / fd.brep_area;
            if (std::isfinite(rel_err) && rel_err > out.max_face_area_rel_error) {
                out.max_face_area_rel_error = rel_err;
            }
            if (fd.is_planar) {
                const double abs_diff = std::abs(fd.tri_area_sum - fd.brep_area);
                const double abs_slack =
                    (fd.brep_area >= 1e-2) ? 1e-3 : std::max(0.05 * fd.brep_area, 1e-11);
                if (rel_err > 0.025 && abs_diff > abs_slack) {
                    return fail(
                        ufid,
                        "Pre-Solve-Konsistenzfehler: Dreiecksflaeche auf planarer Face #" +
                            std::to_string(ufid) + " (" + std::to_string(fd.tri_area_sum) +
                            " mm^2) weicht von B-Rep-Flaeche (" + std::to_string(fd.brep_area) + " mm^2) ab.");
                }
            } else {
                const double abs_slack = std::min(1e-3, 0.15 * fd.brep_area);
                const double lo = 0.70 * fd.brep_area - abs_slack;
                const double hi = 1.15 * fd.brep_area + abs_slack;
                if (fd.tri_area_sum < lo || fd.tri_area_sum > hi) {
                    return fail(
                        ufid,
                        "Pre-Solve-Konsistenzfehler: Dreiecksflaeche auf gekruemmter Face #" +
                            std::to_string(ufid) + " (" + std::to_string(fd.tri_area_sum) +
                            " mm^2) ist inkonsistent mit B-Rep-Flaeche (" + std::to_string(fd.brep_area) + " mm^2).");
                }
            }

            if (fd.tri_area_sum > kDegenerateFaceAreaMm2Check) {
                const gp_Pnt mesh_fc(
                    fd.wc_x / fd.tri_area_sum,
                    fd.wc_y / fd.tri_area_sum,
                    fd.wc_z / fd.tri_area_sum);
                const double fc_dist = mesh_fc.Distance(fd.brep_com);
                const double fc_tol = fd.is_planar
                    ? std::max(fd.face_coord_tol, 0.03 * fd.bbox_diag)
                    : std::max(fd.face_coord_tol, 0.15 * fd.bbox_diag);
                if (!std::isfinite(fc_dist) || fc_dist > fc_tol) {
                    return fail(
                        ufid,
                        "Pre-Solve-Konsistenzfehler: Dreiecks-Flaechenschwerpunkt auf Face #" +
                            std::to_string(ufid) + " weicht um " + std::to_string(fc_dist) +
                            " mm (> " + std::to_string(fc_tol) + " mm) vom B-Rep-Schwerpunkt ab.");
                }
            }

            // 4a. Single-sheet 2D manifold edge topology check (vertex-index AND 3D quantized positions)
            const size_t n_ft = fd.tri_indices.size();
            std::vector<uint64_t> dir_idx_edges;
            std::vector<uint64_t> undir_idx_edges;
            dir_idx_edges.reserve(n_ft * 3);
            undir_idx_edges.reserve(n_ft * 3);

            std::vector<std::pair<PosKey3d, PosKey3d>> dir_pos_edges;
            std::vector<std::pair<PosKey3d, PosKey3d>> undir_pos_edges;
            dir_pos_edges.reserve(n_ft * 3);
            undir_pos_edges.reserve(n_ft * 3);

            std::vector<PlanarHalfEdgeRef> planar_half_edges;
            if (fd.is_planar) {
                planar_half_edges.reserve(n_ft * 3);
            }

            const double origin_x = fd.has_bbox ? fd.bmin_x : 0.0;
            const double origin_y = fd.has_bbox ? fd.bmin_y : 0.0;
            const double origin_z = fd.has_bbox ? fd.bmin_z : 0.0;
            auto make_pos_key = [&](uint32_t vi, PosKey3d& out_k) -> bool {
                const double dx = world_xyz[static_cast<size_t>(vi) * 3] - origin_x;
                const double dy = world_xyz[static_cast<size_t>(vi) * 3 + 1] - origin_y;
                const double dz = world_xyz[static_cast<size_t>(vi) * 3 + 2] - origin_z;
                if (!std::isfinite(dx) || !std::isfinite(dy) || !std::isfinite(dz) ||
                    std::abs(dx) > 1e10 || std::abs(dy) > 1e10 || std::abs(dz) > 1e10) {
                    return false;
                }
                out_k.x = static_cast<int64_t>(std::llround(dx * 1e7));
                out_k.y = static_cast<int64_t>(std::llround(dy * 1e7));
                out_k.z = static_cast<int64_t>(std::llround(dz * 1e7));
                return true;
            };

            for (const uint32_t ti : fd.tri_indices) {
                const uint32_t i0 = indices[static_cast<size_t>(ti) * 3];
                const uint32_t i1 = indices[static_cast<size_t>(ti) * 3 + 1];
                const uint32_t i2 = indices[static_cast<size_t>(ti) * 3 + 2];
                const uint32_t e_pairs[3][2] = {{i0, i1}, {i1, i2}, {i2, i0}};
                for (int ek = 0; ek < 3; ++ek) {
                    const uint32_t a = e_pairs[ek][0];
                    const uint32_t b = e_pairs[ek][1];
                    dir_idx_edges.push_back((static_cast<uint64_t>(a) << 32) | static_cast<uint64_t>(b));
                    const uint32_t lo_i = std::min(a, b);
                    const uint32_t hi_i = std::max(a, b);
                    undir_idx_edges.push_back((static_cast<uint64_t>(lo_i) << 32) | static_cast<uint64_t>(hi_i));
                }
                PosKey3d k0, k1, k2;
                const bool have_keys = make_pos_key(i0, k0) && make_pos_key(i1, k1) && make_pos_key(i2, k2);
                if (have_keys && tri_areas[ti] > kDegenerateFaceAreaMm2Check) {
                    const std::pair<PosKey3d, PosKey3d> pe[3] = {{k0, k1}, {k1, k2}, {k2, k0}};
                    for (int ek = 0; ek < 3; ++ek) {
                        if (pe[ek].first != pe[ek].second) {
                            dir_pos_edges.push_back(pe[ek]);
                            if (pe[ek].first < pe[ek].second) {
                                undir_pos_edges.push_back({pe[ek].first, pe[ek].second});
                            } else {
                                undir_pos_edges.push_back({pe[ek].second, pe[ek].first});
                            }
                        }
                    }
                }
                if (fd.is_planar && have_keys && k0 != k1 && k1 != k2 && k2 != k0) {
                    const PosKey3d ks[3] = {k0, k1, k2};
                    const uint32_t vs[3] = {i0, i1, i2};
                    for (int ek = 0; ek < 3; ++ek) {
                        const int nk = (ek + 1) % 3;
                        PlanarHalfEdgeRef ref{};
                        ref.va = vs[ek];
                        ref.vb = vs[nk];
                        if (ks[ek] < ks[nk]) {
                            ref.lo = ks[ek];
                            ref.hi = ks[nk];
                            ref.forward = true;
                        } else {
                            ref.lo = ks[nk];
                            ref.hi = ks[ek];
                            ref.forward = false;
                        }
                        planar_half_edges.push_back(ref);
                    }
                }
            }

            std::sort(dir_idx_edges.begin(), dir_idx_edges.end());
            for (size_t k = 1; k < dir_idx_edges.size(); ++k) {
                if (dir_idx_edges[k] == dir_idx_edges[k - 1]) {
                    return fail(
                        ufid,
                        "Pre-Solve-Konsistenzfehler: Doppelte gerichtete Halbkante (duplizierte Dreiecksschicht) auf Face #" +
                            std::to_string(ufid) + ".");
                }
            }
            std::sort(undir_idx_edges.begin(), undir_idx_edges.end());
            for (size_t k = 2; k < undir_idx_edges.size(); ++k) {
                if (undir_idx_edges[k] == undir_idx_edges[k - 2]) {
                    return fail(
                        ufid,
                        "Pre-Solve-Konsistenzfehler: Nicht-manifaltige Kante mit >= 3 Dreiecken auf Face #" +
                            std::to_string(ufid) + ".");
                }
            }
            std::sort(dir_pos_edges.begin(), dir_pos_edges.end());
            for (size_t k = 1; k < dir_pos_edges.size(); ++k) {
                if (dir_pos_edges[k] == dir_pos_edges[k - 1]) {
                    return fail(
                        ufid,
                        "Pre-Solve-Konsistenzfehler: Doppelte gerichtete 3D-Halbkante (ueberlappende Vertex-Duplikate) auf Face #" +
                            std::to_string(ufid) + ".");
                }
            }
            std::sort(undir_pos_edges.begin(), undir_pos_edges.end());
            for (size_t k = 2; k < undir_pos_edges.size(); ++k) {
                if (undir_pos_edges[k] == undir_pos_edges[k - 2]) {
                    return fail(
                        ufid,
                        "Pre-Solve-Konsistenzfehler: Nicht-manifaltige 3D-Kante mit >= 3 Dreiecken auf Face #" +
                            std::to_string(ufid) + ".");
                }
            }

            // 4b. Map all face triangles into canonical CCW natural 2D (u, v) coordinates
            //     (with periodic seam unwrap & polar/apex splitting)
            std::vector<Tri2d> tris_2d;
            tris_2d.reserve(n_ft + 16);

            auto push_tri2d = [&](double u0, double v0, double u1, double v1, double u2, double v2, uint32_t orig_ti) {
                if (!std::isfinite(u0) || !std::isfinite(v0) ||
                    !std::isfinite(u1) || !std::isfinite(v1) ||
                    !std::isfinite(u2) || !std::isfinite(v2)) {
                    return;
                }
                if (fd.u_periodic) {
                    u1 = unwrap_near(u1, u0, fd.u_period);
                    u2 = unwrap_near(u2, u0, fd.u_period);
                }
                if (fd.v_periodic) {
                    v1 = unwrap_near(v1, v0, fd.v_period);
                    v2 = unwrap_near(v2, v0, fd.v_period);
                }
                double area2 = (u1 - u0) * (v2 - v0) - (u2 - u0) * (v1 - v0);
                if (!std::isfinite(area2)) {
                    return;
                }
                if (area2 < 0.0) {
                    std::swap(u1, u2);
                    std::swap(v1, v2);
                    area2 = -area2;
                }
                if (area2 <= 1e-22) {
                    return;
                }
                Tri2d t{};
                t.u0 = u0; t.v0 = v0;
                t.u1 = u1; t.v1 = v1;
                t.u2 = u2; t.v2 = v2;
                t.umin = std::min({u0, u1, u2});
                t.umax = std::max({u0, u1, u2});
                t.vmin = std::min({v0, v1, v2});
                t.vmax = std::max({v0, v1, v2});
                t.uc = (u0 + u1 + u2) / 3.0;
                t.vc = (v0 + v1 + v2) / 3.0;
                t.inv_area2 = 1.0 / area2;
                t.abs_area2 = area2;
                t.orig_ti = orig_ti;
                tris_2d.push_back(t);
            };

            const gp_Vec cone_ax = (fd.surface_type == 2) ? gp_Vec(fd.cone.Axis().Direction()) : gp_Vec(0.0, 0.0, 1.0);
            const gp_Pnt cone_loc = (fd.surface_type == 2) ? fd.cone.Location() : gp_Pnt(0.0, 0.0, 0.0);
            const double cone_apex_tol = std::max(1e-5, std::min(1e-3, 1e-4 * fd.bbox_diag));

            for (const uint32_t ti : fd.tri_indices) {
                if (tri_areas[ti] <= kDegenerateFaceAreaMm2Check) {
                    continue;
                }
                const uint32_t idx[3] = {
                    indices[static_cast<size_t>(ti) * 3],
                    indices[static_cast<size_t>(ti) * 3 + 1],
                    indices[static_cast<size_t>(ti) * 3 + 2]
                };
                if (!vert_has_uv[idx[0]] || !vert_has_uv[idx[1]] || !vert_has_uv[idx[2]]) {
                    return fail(
                        ufid,
                        "Pre-Solve-Konsistenzfehler: 2D-Parameterprojektion (u, v) fuer Dreieck #" +
                            std::to_string(ti) + " auf Face #" + std::to_string(ufid) + " nicht bestimmbar.");
                }
                const double us[3] = {vert_u[idx[0]], vert_u[idx[1]], vert_u[idx[2]]};
                const double vs[3] = {vert_v[idx[0]], vert_v[idx[1]], vert_v[idx[2]]};

                if (fd.surface_type == 3 || fd.surface_type == 2) {
                    bool is_sing[3] = {false, false, false};
                    int sing_count = 0;
                    int sing_idx = -1;
                    for (int k = 0; k < 3; ++k) {
                        if (fd.surface_type == 3) {
                            is_sing[k] = (std::cos(vs[k]) < 1e-4);
                        } else {
                            const gp_Pnt pk(
                                world_xyz[static_cast<size_t>(idx[k]) * 3],
                                world_xyz[static_cast<size_t>(idx[k]) * 3 + 1],
                                world_xyz[static_cast<size_t>(idx[k]) * 3 + 2]);
                            const gp_Vec rel(cone_loc, pk);
                            const gp_Vec perp = rel - cone_ax * rel.Dot(cone_ax);
                            is_sing[k] = (perp.Magnitude() <= cone_apex_tol);
                        }
                        if (is_sing[k]) {
                            ++sing_count;
                            sing_idx = k;
                        }
                    }
                    if (sing_count >= 2) {
                        continue;
                    }
                    if (sing_count == 1) {
                        const int a = (sing_idx + 1) % 3;
                        const int b = (sing_idx + 2) % 3;
                        const double ua = us[a];
                        const double ub = unwrap_near(us[b], ua, 2.0 * M_PI);
                        const double v_sing = vs[sing_idx];
                        push_tri2d(ua, v_sing, ua, vs[a], ub, vs[b], ti);
                        push_tri2d(ua, v_sing, ub, vs[b], ub, v_sing, ti);
                        continue;
                    }
                }
                push_tri2d(us[0], vs[0], us[1], vs[1], us[2], vs[2], ti);
            }

            if (tris_2d.empty()) {
                return fail(
                    ufid,
                    "Pre-Solve-Konsistenzfehler: Keine nicht-degenerierten 2D-Dreiecke auf Face #" +
                        std::to_string(ufid) + ".");
            }

            // Compute metric scale factors converting (du, dv) to physical millimeters
            double du_scale_mm = 1.0;
            double dv_scale_mm = 1.0;
            if (fd.surface_type == 1) {
                du_scale_mm = std::max(fd.cyl.Radius(), 1e-3);
                dv_scale_mm = 1.0;
            } else if (fd.surface_type == 2) {
                const double v_mid = 0.5 * (fd.vmin + fd.vmax);
                const double r_mid = std::abs(
                    fd.cone.RefRadius() + v_mid * std::sin(fd.cone.SemiAngle()));
                du_scale_mm = std::max(r_mid, 1e-3);
                dv_scale_mm = 1.0;
            } else if (fd.surface_type == 3) {
                const double r = std::max(fd.sph.Radius(), 1e-3);
                du_scale_mm = r;
                dv_scale_mm = r;
            } else if (fd.surface_type == 4) {
                du_scale_mm = std::max(fd.tor.MajorRadius(), 1e-3);
                dv_scale_mm = std::max(fd.tor.MinorRadius(), 1e-3);
            } else if (fd.surface_type >= 5 && !fd.raw_surf.IsNull()) {
                try {
                    gp_Pnt qp;
                    gp_Vec d1u, d1v;
                    fd.raw_surf->D1(0.5 * (fd.umin + fd.umax), 0.5 * (fd.vmin + fd.vmax), qp, d1u, d1v);
                    const double mu = d1u.Magnitude();
                    const double mv = d1v.Magnitude();
                    if (std::isfinite(mu) && mu > 1e-6) du_scale_mm = mu;
                    if (std::isfinite(mv) && mv > 1e-6) dv_scale_mm = mv;
                } catch (const Standard_Failure&) {
                }
            }

            // Build uniform 2D grid acceleration structure for faces with > 24 triangles
            const bool use_grid = (tris_2d.size() > 24);
            int grid_n = 1;
            double gu_min = 0.0, gu_span = 1.0;
            double gv_min = 0.0, gv_span = 1.0;
            std::vector<std::vector<uint32_t>> grid_cells;

            auto mod_pos = [](double val, double period) -> double {
                double m = std::fmod(val, period);
                if (m < 0.0) m += period;
                return m;
            };
            auto wrap_cell = [](int c, int n) -> int {
                int r = c % n;
                return (r < 0) ? (r + n) : r;
            };

            auto tri_grid_bounds = [&](const Tri2d& t, int& cu0, int& cu1, int& cv0, int& cv1) {
                const double pad_u = (t.umax - t.umin) * kOuterBaryEps + 1e-9;
                const double pad_v = (t.vmax - t.vmin) * kOuterBaryEps + 1e-9;
                cu0 = 0;
                cu1 = grid_n - 1;
                if (fd.u_periodic) {
                    if ((t.umax - t.umin) + 2.0 * pad_u < fd.u_period) {
                        cu0 = static_cast<int>(std::floor((t.umin - pad_u) / fd.u_period * grid_n));
                        cu1 = static_cast<int>(std::floor((t.umax + pad_u) / fd.u_period * grid_n));
                        if (cu1 - cu0 >= grid_n) {
                            cu0 = 0;
                            cu1 = grid_n - 1;
                        }
                    }
                } else {
                    cu0 = std::clamp(
                        static_cast<int>(std::floor((t.umin - pad_u - gu_min) / gu_span * grid_n)),
                        0,
                        grid_n - 1);
                    cu1 = std::clamp(
                        static_cast<int>(std::floor((t.umax + pad_u - gu_min) / gu_span * grid_n)),
                        0,
                        grid_n - 1);
                }
                cv0 = 0;
                cv1 = grid_n - 1;
                if (fd.v_periodic) {
                    if ((t.vmax - t.vmin) + 2.0 * pad_v < fd.v_period) {
                        cv0 = static_cast<int>(std::floor((t.vmin - pad_v) / fd.v_period * grid_n));
                        cv1 = static_cast<int>(std::floor((t.vmax + pad_v) / fd.v_period * grid_n));
                        if (cv1 - cv0 >= grid_n) {
                            cv0 = 0;
                            cv1 = grid_n - 1;
                        }
                    }
                } else {
                    cv0 = std::clamp(
                        static_cast<int>(std::floor((t.vmin - pad_v - gv_min) / gv_span * grid_n)),
                        0,
                        grid_n - 1);
                    cv1 = std::clamp(
                        static_cast<int>(std::floor((t.vmax + pad_v - gv_min) / gv_span * grid_n)),
                        0,
                        grid_n - 1);
                }
            };

            if (use_grid) {
                grid_n = std::clamp(
                    static_cast<int>(std::sqrt(static_cast<double>(tris_2d.size()))),
                    4,
                    64);
                if (fd.u_periodic) {
                    gu_min = 0.0;
                    gu_span = fd.u_period;
                } else {
                    double lo = fd.has_uv_bounds ? fd.umin : tris_2d[0].umin;
                    double hi = fd.has_uv_bounds ? fd.umax : tris_2d[0].umax;
                    for (const auto& t : tris_2d) {
                        if (t.umin < lo) lo = t.umin;
                        if (t.umax > hi) hi = t.umax;
                    }
                    gu_min = lo;
                    gu_span = std::max(hi - lo, 1e-9);
                }
                if (fd.v_periodic) {
                    gv_min = 0.0;
                    gv_span = fd.v_period;
                } else {
                    double lo = fd.has_uv_bounds ? fd.vmin : tris_2d[0].vmin;
                    double hi = fd.has_uv_bounds ? fd.vmax : tris_2d[0].vmax;
                    for (const auto& t : tris_2d) {
                        if (t.vmin < lo) lo = t.vmin;
                        if (t.vmax > hi) hi = t.vmax;
                    }
                    gv_min = lo;
                    gv_span = std::max(hi - lo, 1e-9);
                }
                grid_cells.resize(static_cast<size_t>(grid_n * grid_n));
                for (uint32_t k = 0; k < static_cast<uint32_t>(tris_2d.size()); ++k) {
                    int cu0 = 0, cu1 = 0, cv0 = 0, cv1 = 0;
                    tri_grid_bounds(tris_2d[k], cu0, cu1, cv0, cv1);
                    for (int iu = cu0; iu <= cu1; ++iu) {
                        const int wu = fd.u_periodic ? wrap_cell(iu, grid_n) : iu;
                        for (int iv = cv0; iv <= cv1; ++iv) {
                            const int wv = fd.v_periodic ? wrap_cell(iv, grid_n) : iv;
                            grid_cells[static_cast<size_t>(wu * grid_n + wv)].push_back(k);
                        }
                    }
                }
            }

            // 4c. EXACT 2D triangle-triangle overlap check (Sutherland-Hodgman convex clipping)
            //     across ALL grid-adjacent candidate pairs on this face. Rejects positive-area
            //     overlaps even for narrow edge-overlap strips and near-slivers (< 1e-3 mm alt)
            //     where fixed barycentric probes and finite UV grids miss!
            const double uv_area_scale = du_scale_mm * dv_scale_mm;
            const double overlap_width_eps_mm = (fd.surface_type <= 4)
                ? std::min(2e-5, std::max(1e-8, 5e-7 * fd.real_bbox_diag))
                : std::min(5e-4, std::max(1e-5, 2.0 * fd.face_tol));
            const double overlap_area_floor_uv = 1e-12 * std::max(fd.uv_bbox_area, 1e-18);

            auto tris_have_positive_overlap_shifted = [&](
                const Tri2d& a,
                const Tri2d& b,
                double su,
                double sv,
                double& out_overlap_mm2) -> bool {
                if (a.umax <= b.umin + su || b.umax + su <= a.umin ||
                    a.vmax <= b.vmin + sv || b.vmax + sv <= a.vmin) {
                    return false;
                }
                struct Pt2 { double u; double v; };
                Pt2 poly[9] = {
                    {0.0, 0.0},
                    {a.u1 - a.u0, a.v1 - a.v0},
                    {a.u2 - a.u0, a.v2 - a.v0},
                };
                int n_poly = 3;
                const Pt2 bpts[3] = {
                    {(b.u0 + su) - a.u0, (b.v0 + sv) - a.v0},
                    {(b.u1 + su) - a.u0, (b.v1 + sv) - a.v0},
                    {(b.u2 + su) - a.u0, (b.v2 + sv) - a.v0},
                };
                for (int ek = 0; ek < 3; ++ek) {
                    const Pt2& p0 = bpts[ek];
                    const Pt2& p1 = bpts[(ek + 1) % 3];
                    const double eu = p1.u - p0.u;
                    const double ev = p1.v - p0.v;
                    Pt2 next_poly[9];
                    int n_next = 0;
                    bool any_pos = false;
                    Pt2 prev = poly[n_poly - 1];
                    double d_prev = eu * (prev.v - p0.v) - ev * (prev.u - p0.u);
                    for (int i = 0; i < n_poly; ++i) {
                        const Pt2 cur = poly[i];
                        const double d_cur = eu * (cur.v - p0.v) - ev * (cur.u - p0.u);
                        if (d_cur > 0.0) {
                            any_pos = true;
                        }
                        const bool prev_in = (d_prev >= 0.0);
                        const bool cur_in = (d_cur >= 0.0);
                        if (prev_in != cur_in) {
                            const double denom = d_prev - d_cur;
                            if (std::abs(denom) > 1e-30 && n_next < 9) {
                                const double t = std::clamp(d_prev / denom, 0.0, 1.0);
                                next_poly[n_next++] = {
                                    prev.u + t * (cur.u - prev.u),
                                    prev.v + t * (cur.v - prev.v)
                                };
                            }
                        }
                        if (cur_in && n_next < 9) {
                            next_poly[n_next++] = cur;
                        }
                        prev = cur;
                        d_prev = d_cur;
                    }
                    if (!any_pos || n_next < 3) {
                        return false;
                    }
                    n_poly = n_next;
                    for (int i = 0; i < n_poly; ++i) {
                        poly[i] = next_poly[i];
                    }
                }
                double area2_uv = 0.0;
                double perim_mm = 0.0;
                for (int i = 0; i < n_poly; ++i) {
                    const int j = (i + 1) % n_poly;
                    area2_uv += (poly[i].u - poly[0].u) * (poly[j].v - poly[0].v)
                              - (poly[j].u - poly[0].u) * (poly[i].v - poly[0].v);
                    const double du_mm = (poly[j].u - poly[i].u) * du_scale_mm;
                    const double dv_mm = (poly[j].v - poly[i].v) * dv_scale_mm;
                    perim_mm += std::hypot(du_mm, dv_mm);
                }
                const double inter_area_uv = 0.5 * std::abs(area2_uv);
                if (!std::isfinite(inter_area_uv) || inter_area_uv <= overlap_area_floor_uv) {
                    return false;
                }
                const double min_tri_uv = 0.5 * std::min(a.abs_area2, b.abs_area2);
                const double inter_area_mm2 = inter_area_uv * uv_area_scale;
                const double overlap_width_mm =
                    (perim_mm > 1e-18) ? (2.0 * inter_area_mm2 / perim_mm) : 0.0;
                if (overlap_width_mm > overlap_width_eps_mm &&
                    (inter_area_uv > 1e-6 * min_tri_uv || inter_area_uv > 1e-9 * std::max(fd.uv_bbox_area, 1e-18))) {
                    out_overlap_mm2 = inter_area_mm2;
                    return true;
                }
                return false;
            };

            auto check_tri_pair_overlap = [&](const Tri2d& a, const Tri2d& b, double& out_overlap_mm2) -> bool {
                if (a.orig_ti == b.orig_ti) {
                    return false;
                }
                double u_shifts[3] = {0.0, 0.0, 0.0};
                int n_u_shifts = 1;
                if (fd.u_periodic) {
                    const double base_su = fd.u_period * std::round((a.uc - b.uc) / fd.u_period);
                    u_shifts[0] = base_su;
                    if ((a.umax - a.umin) + (b.umax - b.umin) > 0.45 * fd.u_period) {
                        u_shifts[1] = base_su - fd.u_period;
                        u_shifts[2] = base_su + fd.u_period;
                        n_u_shifts = 3;
                    }
                }
                double v_shifts[3] = {0.0, 0.0, 0.0};
                int n_v_shifts = 1;
                if (fd.v_periodic) {
                    const double base_sv = fd.v_period * std::round((a.vc - b.vc) / fd.v_period);
                    v_shifts[0] = base_sv;
                    if ((a.vmax - a.vmin) + (b.vmax - b.vmin) > 0.45 * fd.v_period) {
                        v_shifts[1] = base_sv - fd.v_period;
                        v_shifts[2] = base_sv + fd.v_period;
                        n_v_shifts = 3;
                    }
                }
                for (int isu = 0; isu < n_u_shifts; ++isu) {
                    for (int isv = 0; isv < n_v_shifts; ++isv) {
                        if (tris_have_positive_overlap_shifted(
                                a, b, u_shifts[isu], v_shifts[isv], out_overlap_mm2)) {
                            return true;
                        }
                    }
                }
                return false;
            };

            if (!use_grid) {
                for (size_t ia = 0; ia < tris_2d.size(); ++ia) {
                    for (size_t ib = ia + 1; ib < tris_2d.size(); ++ib) {
                        double ov_mm2 = 0.0;
                        if (check_tri_pair_overlap(tris_2d[ia], tris_2d[ib], ov_mm2)) {
                            return fail(
                                ufid,
                                "Pre-Solve-Konsistenzfehler: Exakte 2D-Dreiecksueberlappung auf Face #" +
                                    std::to_string(ufid) + " zwischen Dreieck #" +
                                    std::to_string(tris_2d[ia].orig_ti) + " und #" +
                                    std::to_string(tris_2d[ib].orig_ti) + " (Ueberlappungsflaeche=" +
                                    std::to_string(ov_mm2) + " mm^2).");
                        }
                    }
                }
            } else {
                std::vector<uint32_t> seen_stamp(tris_2d.size(), 0);
                for (uint32_t ia = 0; ia < static_cast<uint32_t>(tris_2d.size()); ++ia) {
                    const uint32_t stamp = ia + 1;
                    int cu0 = 0, cu1 = 0, cv0 = 0, cv1 = 0;
                    tri_grid_bounds(tris_2d[ia], cu0, cu1, cv0, cv1);
                    for (int iu = cu0; iu <= cu1; ++iu) {
                        const int wu = fd.u_periodic ? wrap_cell(iu, grid_n) : iu;
                        for (int iv = cv0; iv <= cv1; ++iv) {
                            const int wv = fd.v_periodic ? wrap_cell(iv, grid_n) : iv;
                            const auto& cell = grid_cells[static_cast<size_t>(wu * grid_n + wv)];
                            for (const uint32_t ib : cell) {
                                if (ib <= ia || seen_stamp[ib] == stamp) {
                                    continue;
                                }
                                seen_stamp[ib] = stamp;
                                double ov_mm2 = 0.0;
                                if (check_tri_pair_overlap(tris_2d[ia], tris_2d[ib], ov_mm2)) {
                                    return fail(
                                        ufid,
                                        "Pre-Solve-Konsistenzfehler: Exakte 2D-Dreiecksueberlappung auf Face #" +
                                            std::to_string(ufid) + " zwischen Dreieck #" +
                                            std::to_string(tris_2d[ia].orig_ti) + " und #" +
                                            std::to_string(tris_2d[ib].orig_ti) + " (Ueberlappungsflaeche=" +
                                            std::to_string(ov_mm2) + " mm^2).");
                                }
                            }
                        }
                    }
                }
            }

            // 4c-planar. Exact planar outer/inner wire boundary half-edge chain & polygonal
            //            area-conservation check:
            //            - Every unmatched boundary half-edge of a planar face triangulation MUST lie
            //              on a B-Rep boundary edge (closing ALL interior holes of ANY size on planar
            //              faces, whether polygonal or curved-edge!).
            //            - For pure polygonal planar faces (all Line edges), zero-overlap + boundary
            //              containment + tight area conservation proves complete planar coverage.
            if (fd.is_planar && !planar_half_edges.empty()) {
                ensure_fast_edges(fd);
                bool is_pure_polygonal_planar = fd.all_edges_fast && !fd.fast_edges.empty();
                double planar_line_perimeter = 0.0;
                if (is_pure_polygonal_planar) {
                    for (const auto& fe : fd.fast_edges) {
                        if (fe.kind != 1) {
                            is_pure_polygonal_planar = false;
                            break;
                        }
                        planar_line_perimeter += (fe.last - fe.first);
                    }
                }

                std::sort(planar_half_edges.begin(), planar_half_edges.end());
                const double bnd_edge_tol = std::max(fd.eff_vertex_tol, 2.0 * fd.face_tol);
                size_t unmatched_bnd_edges = 0;
                double max_bnd_dist_mm = 0.0;

                size_t pe_i = 0;
                while (pe_i < planar_half_edges.size()) {
                    size_t pe_j = pe_i + 1;
                    while (pe_j < planar_half_edges.size() &&
                           planar_half_edges[pe_j].lo == planar_half_edges[pe_i].lo &&
                           planar_half_edges[pe_j].hi == planar_half_edges[pe_i].hi) {
                        ++pe_j;
                    }
                    const size_t run_len = pe_j - pe_i;
                    if (run_len == 1) {
                        ++unmatched_bnd_edges;
                        const uint32_t va = planar_half_edges[pe_i].va;
                        const uint32_t vb = planar_half_edges[pe_i].vb;
                        const gp_Pnt pa(
                            world_xyz[static_cast<size_t>(va) * 3],
                            world_xyz[static_cast<size_t>(va) * 3 + 1],
                            world_xyz[static_cast<size_t>(va) * 3 + 2]);
                        const gp_Pnt pb(
                            world_xyz[static_cast<size_t>(vb) * 3],
                            world_xyz[static_cast<size_t>(vb) * 3 + 1],
                            world_xyz[static_cast<size_t>(vb) * 3 + 2]);
                        const gp_Pnt pm(
                            0.5 * (pa.X() + pb.X()),
                            0.5 * (pa.Y() + pb.Y()),
                            0.5 * (pa.Z() + pb.Z()));

                        uint8_t ka = 0, kb = 0, km = 0;
                        double ra = 0.0, rb = 0.0, rm = 0.0;
                        const double da = dist_to_face_boundary_edges(fd, pa, bnd_edge_tol, ka, ra);
                        const double db = dist_to_face_boundary_edges(fd, pb, bnd_edge_tol, kb, rb);
                        if (!std::isfinite(da) || da > bnd_edge_tol ||
                            !std::isfinite(db) || db > bnd_edge_tol) {
                            return fail(
                                ufid,
                                "Pre-Solve-Konsistenzfehler: Offene Innenkante / Lochgrenze auf planarer Face #" +
                                    std::to_string(ufid) + " (Endpunkt-Randabstand da=" +
                                    std::to_string(da) + " mm, db=" + std::to_string(db) +
                                    " mm > tol=" + std::to_string(bnd_edge_tol) + " mm).");
                        }

                        const double dm = dist_to_face_boundary_edges(fd, pm, bnd_edge_tol, km, rm);
                        const double edge_len = pa.Distance(pb);
                        double mid_tol = bnd_edge_tol;
                        if (!is_pure_polygonal_planar && (!std::isfinite(dm) || dm > bnd_edge_tol)) {
                            // Find if both endpoints lie on a common Circle boundary edge (handles
                            // Line/Circle tangent corners cleanly regardless of edge iteration order).
                            double best_circ_r = 0.0;
                            for (const auto& fe : fd.fast_edges) {
                                if (fe.kind != 2 || fe.radius <= 1e-6) {
                                    continue;
                                }
                                if (std::abs(pa.Distance(fe.p0) - fe.radius) > bnd_edge_tol + 1e-6 ||
                                    std::abs(pb.Distance(fe.p0) - fe.radius) > bnd_edge_tol + 1e-6) {
                                    continue;
                                }
                                if (dist_point_to_fast_edge(fe, pa) <= bnd_edge_tol &&
                                    dist_point_to_fast_edge(fe, pb) <= bnd_edge_tol) {
                                    if (best_circ_r <= 0.0 || fe.radius < best_circ_r) {
                                        best_circ_r = fe.radius;
                                    }
                                }
                            }
                            if (best_circ_r <= 0.0 && km == 2 && rm > 1e-6) {
                                best_circ_r = rm;
                            }
                            if (best_circ_r > 1e-6) {
                                const double half_l = 0.5 * edge_len;
                                const double sag = (half_l < best_circ_r)
                                    ? (best_circ_r - std::sqrt(std::max(0.0, best_circ_r * best_circ_r - half_l * half_l)))
                                    : best_circ_r;
                                mid_tol = std::max(bnd_edge_tol, 1.35 * sag + bnd_edge_tol);
                            } else if (!fd.all_edges_fast || km == 3 || ka == 3 || kb == 3) {
                                mid_tol = std::max(bnd_edge_tol, 0.25 * edge_len + bnd_edge_tol);
                            }
                        }
                        if (!std::isfinite(dm) || dm > mid_tol) {
                            return fail(
                                ufid,
                                "Pre-Solve-Konsistenzfehler: Randkante auf planarer Face #" +
                                    std::to_string(ufid) + " weicht im Mittelpunkt um " +
                                    std::to_string(dm) + " mm (> " + std::to_string(mid_tol) +
                                    " mm) vom B-Rep-Rand ab (Loch oder unzulaessige Sehne).");
                        }
                        max_bnd_dist_mm = std::max({max_bnd_dist_mm, da, db, dm});
                    }
                    pe_i = pe_j;
                }

                if (unmatched_bnd_edges < 3) {
                    return fail(
                        ufid,
                        "Pre-Solve-Konsistenzfehler: Planare Face #" + std::to_string(ufid) +
                            " besitzt keine geschlossene Randkantenkette (unmatched_bnd_edges=" +
                            std::to_string(unmatched_bnd_edges) + ").");
                }

                if (is_pure_polygonal_planar) {
                    // Exact planar polygonal area conservation: with zero overlaps + boundary
                    // containment proved above, area slack is bounded strictly by quantization/1e-9.
                    const bool is_legacy_f32 = (vertex_tol_mm > coord_tol_f64_mm * 1.5);
                    const double quant_bound_mm = is_legacy_f32
                        ? fd.eff_vertex_tol
                        : std::min(fd.eff_vertex_tol, std::max(2.0 * fd.face_tol, 2e-6 * fd.bbox_diag));
                    const double exact_poly_slack = std::max(
                        1e-9 * std::max(1.0, fd.brep_area),
                        planar_line_perimeter * std::max(quant_bound_mm, 1e-9) + 1e-9);
                    const double abs_diff = std::abs(fd.tri_area_sum - fd.brep_area);
                    if (abs_diff > exact_poly_slack) {
                        return fail(
                            ufid,
                            "Pre-Solve-Konsistenzfehler: Exakte planare Flaechenerhaltung auf Polygon-Face #" +
                                std::to_string(ufid) + " verletzt (mesh=" +
                                std::to_string(fd.tri_area_sum) + " mm^2 vs brep=" +
                                std::to_string(fd.brep_area) + " mm^2, diff=" +
                                std::to_string(abs_diff) + " mm^2 > slack=" +
                                std::to_string(exact_poly_slack) + " mm^2).");
                    }
                }
                (void)max_bnd_dist_mm;
            }

            auto query_point_2d = [&](double uq, double vq, int& out_strict_hits, int& out_inclusive_hits) {
                out_strict_hits = 0;
                out_inclusive_hits = 0;
                uint32_t first_strict_ti = std::numeric_limits<uint32_t>::max();
                uint32_t first_incl_ti = std::numeric_limits<uint32_t>::max();

                auto test_tri = [&](const Tri2d& t) -> bool {
                    const double uw = fd.u_periodic ? unwrap_near(uq, t.uc, fd.u_period) : uq;
                    const double vw = fd.v_periodic ? unwrap_near(vq, t.vc, fd.v_period) : vq;
                    const double u_pad = (t.umax - t.umin) * kOuterBaryEps + 1e-12;
                    const double v_pad = (t.vmax - t.vmin) * kOuterBaryEps + 1e-12;
                    if (uw < t.umin - u_pad || uw > t.umax + u_pad ||
                        vw < t.vmin - v_pad || vw > t.vmax + v_pad) {
                        return false;
                    }
                    const double w0 = ((t.u1 - uw) * (t.v2 - vw) - (t.u2 - uw) * (t.v1 - vw)) * t.inv_area2;
                    const double w1 = ((t.u2 - uw) * (t.v0 - vw) - (t.u0 - uw) * (t.v2 - vw)) * t.inv_area2;
                    const double w2 = 1.0 - w0 - w1;
                    if (w0 >= -kOuterBaryEps && w1 >= -kOuterBaryEps && w2 >= -kOuterBaryEps) {
                        if (out_inclusive_hits == 0) {
                            first_incl_ti = t.orig_ti;
                            out_inclusive_hits = 1;
                        } else if (t.orig_ti != first_incl_ti) {
                            out_inclusive_hits = 2;
                        }
                        if (w0 > kStrictBaryEps && w1 > kStrictBaryEps && w2 > kStrictBaryEps) {
                            if (out_strict_hits == 0) {
                                first_strict_ti = t.orig_ti;
                                out_strict_hits = 1;
                            } else if (t.orig_ti != first_strict_ti) {
                                out_strict_hits = 2;
                                return true; // early-out on confirmed overlap
                            }
                        }
                    }
                    return false;
                };

                if (!use_grid) {
                    for (const auto& t : tris_2d) {
                        if (test_tri(t)) return;
                    }
                } else {
                    const int cu = fd.u_periodic
                        ? wrap_cell(static_cast<int>(std::floor(mod_pos(uq, fd.u_period) / fd.u_period * grid_n)), grid_n)
                        : std::clamp(static_cast<int>(std::floor((uq - gu_min) / gu_span * grid_n)), 0, grid_n - 1);
                    const int cv = fd.v_periodic
                        ? wrap_cell(static_cast<int>(std::floor(mod_pos(vq, fd.v_period) / fd.v_period * grid_n)), grid_n)
                        : std::clamp(static_cast<int>(std::floor((vq - gv_min) / gv_span * grid_n)), 0, grid_n - 1);
                    const auto& cell = grid_cells[static_cast<size_t>(cu * grid_n + cv)];
                    for (const uint32_t k : cell) {
                        if (test_tri(tris_2d[k])) return;
                    }
                }
            };

            // 4d. Deterministic stratified interior B-Rep domain coverage check (13x13 offset grid)
            //     Catches uncovered regions (missing halves, strips, quadrants, corners) AND overlaps!
            if (fd.has_uv_bounds && (fd.umax - fd.umin) > 1e-12 && (fd.vmax - fd.vmin) > 1e-12) {
                const double u_span = fd.umax - fd.umin;
                const double v_span = fd.vmax - fd.vmin;
                const bool use_planar_fast = (fd.surface_type == 0 && ensure_planar_fast(fd));
                const bool use_cyl_fast = (!use_planar_fast && fd.surface_type == 1 && ensure_cyl_band(fd));

                // Precompute exact circle chordal-sag margins for fast planar faces
                std::vector<double> planar_circle_margins;
                double planar_line_margin = 0.0;
                if (use_planar_fast) {
                    planar_line_margin = std::min(
                        0.05 * std::min(u_span, v_span),
                        std::max(3.0 * fd.eff_vertex_tol, 1e-6));
                    if (!fd.planar_circles.empty()) {
                        planar_circle_margins.assign(fd.planar_circles.size(), 0.0);
                        std::vector<double> max_chord_on_circle(fd.planar_circles.size(), 0.0);
                        for (const uint32_t ti : fd.tri_indices) {
                            const uint32_t v_idx[3] = {
                                indices[static_cast<size_t>(ti) * 3],
                                indices[static_cast<size_t>(ti) * 3 + 1],
                                indices[static_cast<size_t>(ti) * 3 + 2]
                            };
                            for (int ek = 0; ek < 3; ++ek) {
                                const uint32_t ia = v_idx[ek];
                                const uint32_t ib = v_idx[(ek + 1) % 3];
                                const double ua = vert_u[ia], va = vert_v[ia];
                                const double ub = vert_u[ib], vb = vert_v[ib];
                                const double elen = std::hypot(ub - ua, vb - va);
                                for (size_t ci = 0; ci < fd.planar_circles.size(); ++ci) {
                                    const auto& c = fd.planar_circles[ci];
                                    const double on_tol = std::max(4.0 * fd.eff_vertex_tol, 1e-2);
                                    const double da = std::abs(std::hypot(ua - c.cu, va - c.cv) - c.r);
                                    const double db = std::abs(std::hypot(ub - c.cu, vb - c.cv) - c.r);
                                    if (da <= on_tol && db <= on_tol && elen > max_chord_on_circle[ci]) {
                                        max_chord_on_circle[ci] = elen;
                                    }
                                }
                            }
                        }
                        for (size_t ci = 0; ci < fd.planar_circles.size(); ++ci) {
                            const double r = fd.planar_circles[ci].r;
                            const double ch = max_chord_on_circle[ci];
                            double sag = 0.0;
                            if (ch > 0.0 && ch < 2.0 * r) {
                                sag = r - std::sqrt(std::max(0.0, r * r - 0.25 * ch * ch));
                            }
                            planar_circle_margins[ci] = std::min(
                                std::min(0.20 * r, 1.5),
                                std::max(3.0 * fd.eff_vertex_tol, 1.5 * sag + 2.0 * fd.eff_vertex_tol));
                        }
                    }
                }

                // Precompute UV inset margins for general BRepTopAdaptor_FClass2d faces
                double gen_du_margin = 0.0;
                double gen_dv_margin = 0.0;
                if (!use_planar_fast && !use_cyl_fast) {
                    const double phys_sag = std::min(
                        0.5,
                        std::max(3.0 * fd.eff_vertex_tol, 0.06 * fd.max_tri_edge_mm));
                    gen_du_margin = std::clamp(phys_sag / du_scale_mm, 1e-6 * u_span, 0.12 * u_span);
                    gen_dv_margin = std::clamp(phys_sag / dv_scale_mm, 1e-6 * v_span, 0.12 * v_span);
                }

                auto is_strictly_interior_brep_uv = [&](double su, double sv, bool require_inset) -> bool {
                    if (use_planar_fast) {
                        if (classify_planar_fast(fd, su, sv, 0.0) == 0) {
                            return false;
                        }
                        if (!require_inset) {
                            return true;
                        }
                        for (size_t ci = 0; ci < fd.planar_circles.size(); ++ci) {
                            const auto& c = fd.planar_circles[ci];
                            const double d = std::hypot(su - c.cu, sv - c.cv);
                            if (std::abs(d - c.r) <= planar_circle_margins[ci]) {
                                return false;
                            }
                        }
                        const double lm2 = planar_line_margin * planar_line_margin;
                        for (const auto& loop : fd.planar_poly_loops) {
                            for (const auto& s : loop) {
                                const double dx = s.u1 - s.u0;
                                const double dy = s.v1 - s.v0;
                                const double l2 = dx * dx + dy * dy;
                                double t = 0.0;
                                if (l2 > 1e-24) {
                                    t = std::clamp(((su - s.u0) * dx + (sv - s.v0) * dy) / l2, 0.0, 1.0);
                                }
                                const double qu = s.u0 + t * dx;
                                const double qv = s.v0 + t * dy;
                                const double d2 = (su - qu) * (su - qu) + (sv - qv) * (sv - qv);
                                if (d2 <= lm2) {
                                    return false;
                                }
                            }
                        }
                        return true;
                    }
                    if (use_cyl_fast) {
                        const double vm = require_inset
                            ? std::min(0.05 * (fd.cyl_vmax - fd.cyl_vmin), std::max(3.0 * fd.eff_vertex_tol, 1e-6))
                            : 0.0;
                        return (sv > fd.cyl_vmin + vm) && (sv < fd.cyl_vmax - vm);
                    }
                    BRepTopAdaptor_FClass2d* fcls = ensure_fclass(fd);
                    if (fcls == nullptr) {
                        return false;
                    }
                    auto classify_uv = [&](double u_test, double v_test) -> bool {
                        try {
                            if (fd.u_periodic && u_span >= fd.u_period - 1e-4) {
                                u_test = fd.umin + mod_pos(u_test - fd.umin, fd.u_period);
                            }
                            if (fd.v_periodic && v_span >= fd.v_period - 1e-4) {
                                v_test = fd.vmin + mod_pos(v_test - fd.vmin, fd.v_period);
                            }
                            const TopAbs_State st = fcls->Perform(gp_Pnt2d(u_test, v_test), Standard_True);
                            return (st == TopAbs_IN);
                        } catch (const Standard_Failure&) {
                            return false;
                        }
                    };
                    if (!classify_uv(su, sv)) {
                        return false;
                    }
                    if (!require_inset) {
                        return true;
                    }
                    // For spheres/cones, stay clear of singular pole/apex boundaries when testing uncovered hits
                    if (fd.surface_type == 3 && std::cos(sv) < 0.05) {
                        return false;
                    }
                    if (fd.surface_type == 2) {
                        const double r_here = std::abs(
                            fd.cone.RefRadius() + sv * std::sin(fd.cone.SemiAngle()));
                        if (r_here <= 5.0 * cone_apex_tol) {
                            return false;
                        }
                    }
                    // Check 4 UV neighbor offsets to stay safely inside curved trim chords
                    return classify_uv(su + gen_du_margin, sv) &&
                           classify_uv(su - gen_du_margin, sv) &&
                           classify_uv(su, sv + gen_dv_margin) &&
                           classify_uv(su, sv - gen_dv_margin);
                };

                for (int iu = 0; iu < kDomainGridN; ++iu) {
                    const double fu = (static_cast<double>(iu) + 0.371) / static_cast<double>(kDomainGridN);
                    const double su = fd.umin + fu * u_span;
                    for (int iv = 0; iv < kDomainGridN; ++iv) {
                        const double fv = (static_cast<double>(iv) + 0.619) / static_cast<double>(kDomainGridN);
                        const double sv = fd.vmin + fv * v_span;

                        int strict_hits = 0;
                        int incl_hits = 0;
                        query_point_2d(su, sv, strict_hits, incl_hits);

                        if (strict_hits >= 2) {
                            if (is_strictly_interior_brep_uv(su, sv, false)) {
                                return fail(
                                    ufid,
                                    "Pre-Solve-Konsistenzfehler: Ueberlappende Dreiecksabdeckung im 2D-Innenbereich von Face #" +
                                        std::to_string(ufid) + " (strict_hits=" + std::to_string(strict_hits) + ").");
                            }
                        } else if (incl_hits == 0) {
                            if (is_strictly_interior_brep_uv(su, sv, true)) {
                                return fail(
                                    ufid,
                                    "Pre-Solve-Konsistenzfehler: Unbedeckter Innenbereich auf Face #" +
                                        std::to_string(ufid) + " (0 Dreiecke bei gueltigem B-Rep-Innenpunkt).");
                            }
                        }
                    }
                }
            }
        }

        out.ok = true;
        return out;
    } catch (const Standard_Failure& ex) {
        return fail(0, std::string("Pre-Solve-Konsistenzfehler (OCCT): ") + occt_err_msg(ex));
    } catch (const std::exception& ex) {
        return fail(0, std::string("Pre-Solve-Konsistenzfehler: ") + ex.what());
    } catch (...) {
        return fail(0, "Pre-Solve-Konsistenzfehler: Unbekannte C++-Ausnahme bei Mesh-BRep-Pruefung.");
    }
}

static void append_json_escaped(std::ostringstream& os, const std::string& s) {
    os << '"';
    for (unsigned char c : s) {
        switch (c) {
            case '"': os << "\\\""; break;
            case '\\': os << "\\\\"; break;
            case '\b': os << "\\b"; break;
            case '\f': os << "\\f"; break;
            case '\n': os << "\\n"; break;
            case '\r': os << "\\r"; break;
            case '\t': os << "\\t"; break;
            default:
                if (c < 0x20) {
                    os << "\\u00" << std::hex << std::setw(2) << std::setfill('0')
                       << static_cast<int>(c) << std::dec;
                } else {
                    os << static_cast<char>(c);
                }
        }
    }
    os << '"';
}

static std::string xcaf_hstring_to_std(const Handle(TCollection_HAsciiString)& h) {
    return h.IsNull() ? std::string() : std::string(h->ToCString());
}

static const char* xcaf_geom_tol_kind_name(XCAFDimTolObjects_GeomToleranceType t) {
    switch (t) {
        case XCAFDimTolObjects_GeomToleranceType_Angularity: return "angularity";
        case XCAFDimTolObjects_GeomToleranceType_CircularRunout: return "circular_runout";
        case XCAFDimTolObjects_GeomToleranceType_CircularityOrRoundness: return "circularity";
        case XCAFDimTolObjects_GeomToleranceType_Coaxiality: return "coaxiality";
        case XCAFDimTolObjects_GeomToleranceType_Concentricity: return "concentricity";
        case XCAFDimTolObjects_GeomToleranceType_Cylindricity: return "cylindricity";
        case XCAFDimTolObjects_GeomToleranceType_Flatness: return "flatness";
        case XCAFDimTolObjects_GeomToleranceType_Parallelism: return "parallelism";
        case XCAFDimTolObjects_GeomToleranceType_Perpendicularity: return "perpendicularity";
        case XCAFDimTolObjects_GeomToleranceType_Position: return "position";
        case XCAFDimTolObjects_GeomToleranceType_ProfileOfLine: return "profile_of_line";
        case XCAFDimTolObjects_GeomToleranceType_ProfileOfSurface: return "profile_of_surface";
        case XCAFDimTolObjects_GeomToleranceType_Straightness: return "straightness";
        case XCAFDimTolObjects_GeomToleranceType_Symmetry: return "symmetry";
        case XCAFDimTolObjects_GeomToleranceType_TotalRunout: return "total_runout";
        default: return "none";
    }
}

static const char* xcaf_dim_kind_name(XCAFDimTolObjects_DimensionType t) {
    switch (t) {
        case XCAFDimTolObjects_DimensionType_Location_CurvedDistance: return "curved_distance";
        case XCAFDimTolObjects_DimensionType_Location_LinearDistance:
        case XCAFDimTolObjects_DimensionType_Location_LinearDistance_FromCenterToOuter:
        case XCAFDimTolObjects_DimensionType_Location_LinearDistance_FromCenterToInner:
        case XCAFDimTolObjects_DimensionType_Location_LinearDistance_FromOuterToCenter:
        case XCAFDimTolObjects_DimensionType_Location_LinearDistance_FromOuterToOuter:
        case XCAFDimTolObjects_DimensionType_Location_LinearDistance_FromOuterToInner:
        case XCAFDimTolObjects_DimensionType_Location_LinearDistance_FromInnerToCenter:
        case XCAFDimTolObjects_DimensionType_Location_LinearDistance_FromInnerToOuter:
        case XCAFDimTolObjects_DimensionType_Location_LinearDistance_FromInnerToInner:
            return "linear_distance";
        case XCAFDimTolObjects_DimensionType_Location_Angular: return "location_angular";
        case XCAFDimTolObjects_DimensionType_Location_Oriented: return "location_oriented";
        case XCAFDimTolObjects_DimensionType_Location_WithPath: return "location_with_path";
        case XCAFDimTolObjects_DimensionType_Size_CurveLength: return "curve_length";
        case XCAFDimTolObjects_DimensionType_Size_Diameter: return "diameter";
        case XCAFDimTolObjects_DimensionType_Size_SphericalDiameter: return "spherical_diameter";
        case XCAFDimTolObjects_DimensionType_Size_Radius: return "radius";
        case XCAFDimTolObjects_DimensionType_Size_SphericalRadius: return "spherical_radius";
        case XCAFDimTolObjects_DimensionType_Size_Thickness: return "thickness";
        case XCAFDimTolObjects_DimensionType_Size_Angular: return "size_angular";
        case XCAFDimTolObjects_DimensionType_Size_WithPath: return "size_with_path";
        case XCAFDimTolObjects_DimensionType_CommonLabel: return "common_label";
        case XCAFDimTolObjects_DimensionType_DimensionPresentation: return "dimension_presentation";
        default: return "other";
    }
}

static const char* xcaf_geom_tol_modif_name(XCAFDimTolObjects_GeomToleranceModif m) {
    switch (m) {
        case XCAFDimTolObjects_GeomToleranceModif_Any_Cross_Section: return "ANY_CROSS_SECTION";
        case XCAFDimTolObjects_GeomToleranceModif_Common_Zone: return "COMMON_ZONE";
        case XCAFDimTolObjects_GeomToleranceModif_Each_Radial_Element: return "EACH_RADIAL_ELEMENT";
        case XCAFDimTolObjects_GeomToleranceModif_Free_State: return "FREE_STATE";
        case XCAFDimTolObjects_GeomToleranceModif_Least_Material_Requirement: return "LEAST_MATERIAL_REQUIREMENT";
        case XCAFDimTolObjects_GeomToleranceModif_Line_Element: return "LINE_ELEMENT";
        case XCAFDimTolObjects_GeomToleranceModif_Major_Diameter: return "MAJOR_DIAMETER";
        case XCAFDimTolObjects_GeomToleranceModif_Maximum_Material_Requirement: return "MAXIMUM_MATERIAL_REQUIREMENT";
        case XCAFDimTolObjects_GeomToleranceModif_Minor_Diameter: return "MINOR_DIAMETER";
        case XCAFDimTolObjects_GeomToleranceModif_Not_Convex: return "NOT_CONVEX";
        case XCAFDimTolObjects_GeomToleranceModif_Pitch_Diameter: return "PITCH_DIAMETER";
        case XCAFDimTolObjects_GeomToleranceModif_Reciprocity_Requirement: return "RECIPROCITY_REQUIREMENT";
        case XCAFDimTolObjects_GeomToleranceModif_Separate_Requirement: return "SEPARATE_REQUIREMENT";
        case XCAFDimTolObjects_GeomToleranceModif_Statistical_Tolerance: return "STATISTICAL_TOLERANCE";
        case XCAFDimTolObjects_GeomToleranceModif_Tangent_Plane: return "TANGENT_PLANE";
        case XCAFDimTolObjects_GeomToleranceModif_All_Around: return "ALL_AROUND";
        case XCAFDimTolObjects_GeomToleranceModif_All_Over: return "ALL_OVER";
        default: return "UNKNOWN";
    }
}

static const char* xcaf_mat_req_name(XCAFDimTolObjects_GeomToleranceMatReqModif m) {
    switch (m) {
        case XCAFDimTolObjects_GeomToleranceMatReqModif_M: return "M";
        case XCAFDimTolObjects_GeomToleranceMatReqModif_L: return "L";
        default: return "";
    }
}

static const char* xcaf_zone_modif_name(XCAFDimTolObjects_GeomToleranceZoneModif z) {
    switch (z) {
        case XCAFDimTolObjects_GeomToleranceZoneModif_Projected: return "projected";
        case XCAFDimTolObjects_GeomToleranceZoneModif_Runout: return "runout";
        case XCAFDimTolObjects_GeomToleranceZoneModif_NonUniform: return "non_uniform";
        default: return "";
    }
}

static char* dup_c_string(const std::string& s) {
    char* buf = static_cast<char*>(std::malloc(s.size() + 1));
    if (buf != nullptr) {
        std::memcpy(buf, s.data(), s.size());
        buf[s.size()] = '\0';
    }
    return buf;
}

static std::string inspect_step_xcaf_pmi_json_impl(const std::string& path) {
    OcctScopedLock kernel_lock(g_occt_kernel_mutex, "InspectStepXcafPmi");
    std::lock_guard<std::mutex> lock(g_occt_exchange_mutex);
    silence_occt_stdout();
    STEPControl_Controller::Init();

    Handle(XCAFApp_Application) app = XCAFApp_Application::GetApplication();
    if (app.IsNull()) {
        throw std::runtime_error("E_IO|OCCT XCAFApp_Application returned null");
    }
    Handle(TDocStd_Document) doc;
    app->NewDocument("MDTV-XCAF", doc);
    if (doc.IsNull()) {
        throw std::runtime_error("E_IO|OCCT XCAF NewDocument failed");
    }

    struct DocCloser {
        Handle(XCAFApp_Application) app;
        Handle(TDocStd_Document) doc;
        ~DocCloser() {
            try {
                if (!app.IsNull() && !doc.IsNull()) {
                    app->Close(doc);
                }
                doc.Nullify();
                app.Nullify();
            } catch (...) {
            }
        }
    } doc_guard{app, doc};

    STEPCAFControl_Reader reader;
    reader.SetGDTMode(Standard_True);
    reader.SetPropsMode(Standard_True);
    reader.SetNameMode(Standard_True);
    reader.SetColorMode(Standard_True);

    IFSelect_ReturnStatus status = reader.ReadFile(path.c_str());
    if (status != IFSelect_RetDone) {
        throw std::runtime_error("E_IO|OCCT STEPCAFControl_Reader ReadFile failed: " + path);
    }
    if (!reader.Transfer(doc)) {
        throw std::runtime_error("E_IO|OCCT STEPCAFControl_Reader Transfer failed: " + path);
    }

    Handle(XCAFDoc_ShapeTool) shape_tool = XCAFDoc_DocumentTool::ShapeTool(doc->Main());
    Handle(XCAFDoc_DimTolTool) dimtol_tool = XCAFDoc_DocumentTool::DimTolTool(doc->Main());
    if (shape_tool.IsNull() || dimtol_tool.IsNull()) {
        throw std::runtime_error("E_IO|OCCT XCAF ShapeTool or DimTolTool is null");
    }

    TDF_LabelSequence roots;
    shape_tool->GetFreeShapes(roots);
    TopTools_IndexedMapOfShape face_map;
    if (roots.Length() == 1) {
        TopoDS_Shape root_shape = shape_tool->GetShape(roots.Value(1));
        if (!root_shape.IsNull()) {
            TopExp::MapShapes(root_shape, TopAbs_FACE, face_map);
        }
    } else if (roots.Length() > 1) {
        BRep_Builder builder;
        TopoDS_Compound comp;
        builder.MakeCompound(comp);
        for (Standard_Integer i = 1; i <= roots.Length(); ++i) {
            TopoDS_Shape s = shape_tool->GetShape(roots.Value(i));
            if (!s.IsNull()) {
                builder.Add(comp, s);
            }
        }
        TopExp::MapShapes(comp, TopAbs_FACE, face_map);
    }

    std::set<uint32_t> referenced_face_ids;
    auto collect_face_ids = [&](const TDF_LabelSequence& seq) -> std::vector<uint32_t> {
        std::vector<uint32_t> ids;
        std::set<uint32_t> seen;
        for (Standard_Integer i = 1; i <= seq.Length(); ++i) {
            TopoDS_Shape sh = shape_tool->GetShape(seq.Value(i));
            if (sh.IsNull()) {
                continue;
            }
            for (TopExp_Explorer ex(sh, TopAbs_FACE); ex.More(); ex.Next()) {
                const Standard_Integer idx = face_map.FindIndex(ex.Current());
                if (idx > 0) {
                    const uint32_t u = static_cast<uint32_t>(idx);
                    if (seen.insert(u).second) {
                        ids.push_back(u);
                        referenced_face_ids.insert(u);
                    }
                }
            }
        }
        return ids;
    };

    auto write_u32_vec = [](std::ostringstream& os, const std::vector<uint32_t>& v) {
        os << '[';
        for (size_t i = 0; i < v.size(); ++i) {
            if (i > 0) os << ',';
            os << v[i];
        }
        os << ']';
    };

    auto finite_or_zero = [](double v) -> double {
        return std::isfinite(v) ? v : 0.0;
    };

    std::ostringstream os;
    os.imbue(std::locale::classic());
    os << std::setprecision(12);
    os << "{\"occt_version\":";
    append_json_escaped(os, OCC_VERSION_COMPLETE);
    os << ",\"root_count\":" << roots.Length()
       << ",\"root_face_count\":" << face_map.Extent();

    // Datums
    TDF_LabelSequence datum_labels;
    dimtol_tool->GetDatumLabels(datum_labels);
    os << ",\"datums\":[";
    bool first_datum = true;
    for (Standard_Integer i = 1; i <= datum_labels.Length(); ++i) {
        Handle(XCAFDoc_Datum) da;
        if (!datum_labels.Value(i).FindAttribute(XCAFDoc_Datum::GetID(), da)) {
            continue;
        }
        Handle(XCAFDimTolObjects_DatumObject) obj = da->GetObject();
        TDF_LabelSequence f1, f2;
        XCAFDoc_DimTolTool::GetRefShapeLabel(datum_labels.Value(i), f1, f2);
        std::vector<uint32_t> fids = collect_face_ids(f1);
        if (!first_datum) os << ',';
        first_datum = false;
        os << "{\"name\":";
        append_json_escaped(os, obj.IsNull() ? std::string() : xcaf_hstring_to_std(obj->GetName()));
        os << ",\"semantic_name\":";
        append_json_escaped(os, obj.IsNull() ? std::string() : xcaf_hstring_to_std(obj->GetSemanticName()));
        os << ",\"position\":" << (obj.IsNull() ? 0 : static_cast<int>(obj->GetPosition()))
           << ",\"face_ids\":";
        write_u32_vec(os, fids);
        os << '}';
    }
    os << ']';

    // Dimensions
    TDF_LabelSequence dim_labels;
    dimtol_tool->GetDimensionLabels(dim_labels);
    os << ",\"dimensions\":[";
    bool first_dim = true;
    for (Standard_Integer i = 1; i <= dim_labels.Length(); ++i) {
        Handle(XCAFDoc_Dimension) dm;
        if (!dim_labels.Value(i).FindAttribute(XCAFDoc_Dimension::GetID(), dm)) {
            continue;
        }
        Handle(XCAFDimTolObjects_DimensionObject) obj = dm->GetObject();
        if (obj.IsNull()) {
            continue;
        }
        TDF_LabelSequence f1, f2;
        XCAFDoc_DimTolTool::GetRefShapeLabel(dim_labels.Value(i), f1, f2);
        std::vector<uint32_t> fids1 = collect_face_ids(f1);
        std::vector<uint32_t> fids2 = collect_face_ids(f2);
        if (!first_dim) os << ',';
        first_dim = false;
        const double raw_lo = finite_or_zero(obj->GetLowerTolValue());
        const double raw_hi = finite_or_zero(obj->GetUpperTolValue());
        const bool is_pm = obj->IsDimWithPlusMinusTolerance();
        const double signed_lo =
            is_pm ? ((std::abs(raw_lo) < 1e-15) ? 0.0 : -raw_lo) : 0.0;
        const bool is_ang =
            (obj->GetType() == XCAFDimTolObjects_DimensionType_Location_Angular ||
             obj->GetType() == XCAFDimTolObjects_DimensionType_Size_Angular);
        os << "{\"kind\":";
        append_json_escaped(os, xcaf_dim_kind_name(obj->GetType()));
        os << ",\"value\":" << finite_or_zero(obj->GetValue())
           << ",\"is_plus_minus\":" << (is_pm ? "true" : "false")
           << ",\"lower_tol\":" << raw_lo
           << ",\"lower_tol_signed\":" << signed_lo
           << ",\"upper_tol\":" << raw_hi
           << ",\"is_range\":" << (obj->IsDimWithRange() ? "true" : "false")
           << ",\"lower_bound\":" << finite_or_zero(obj->GetLowerBound())
           << ",\"upper_bound\":" << finite_or_zero(obj->GetUpperBound())
           << ",\"is_angular\":" << (is_ang ? "true" : "false")
           << ",\"semantic_name\":";
        append_json_escaped(os, xcaf_hstring_to_std(obj->GetSemanticName()));
        os << ",\"face_ids_first\":";
        write_u32_vec(os, fids1);
        os << ",\"face_ids_second\":";
        write_u32_vec(os, fids2);
        os << '}';
    }
    os << ']';

    // Geometric Tolerances
    TDF_LabelSequence gt_labels;
    dimtol_tool->GetGeomToleranceLabels(gt_labels);
    os << ",\"geom_tolerances\":[";
    bool first_gt = true;
    for (Standard_Integer i = 1; i <= gt_labels.Length(); ++i) {
        Handle(XCAFDoc_GeomTolerance) gt;
        if (!gt_labels.Value(i).FindAttribute(XCAFDoc_GeomTolerance::GetID(), gt)) {
            continue;
        }
        Handle(XCAFDimTolObjects_GeomToleranceObject) obj = gt->GetObject();
        if (obj.IsNull()) {
            continue;
        }
        TDF_LabelSequence f1, f2;
        XCAFDoc_DimTolTool::GetRefShapeLabel(gt_labels.Value(i), f1, f2);
        std::vector<uint32_t> fids = collect_face_ids(f1);

        TDF_LabelSequence dseq;
        XCAFDoc_DimTolTool::GetDatumWithObjectOfTolerLabels(gt_labels.Value(i), dseq);
        std::vector<std::pair<int, std::string>> ordered_datums;
        for (Standard_Integer k = 1; k <= dseq.Length(); ++k) {
            Handle(XCAFDoc_Datum) da;
            if (dseq.Value(k).FindAttribute(XCAFDoc_Datum::GetID(), da) && !da->GetObject().IsNull()) {
                ordered_datums.emplace_back(
                    static_cast<int>(da->GetObject()->GetPosition()),
                    xcaf_hstring_to_std(da->GetObject()->GetName()));
            }
        }
        std::stable_sort(
            ordered_datums.begin(),
            ordered_datums.end(),
            [](const auto& a, const auto& b) { return a.first < b.first; });

        if (!first_gt) os << ',';
        first_gt = false;
        os << "{\"kind\":";
        append_json_escaped(os, xcaf_geom_tol_kind_name(obj->GetType()));
        os << ",\"value_mm\":" << finite_or_zero(obj->GetValue())
           << ",\"is_diametral\":"
           << (obj->GetTypeOfValue() == XCAFDimTolObjects_GeomToleranceTypeValue_Diameter ? "true" : "false")
           << ",\"datum_letters\":[";
        for (size_t k = 0; k < ordered_datums.size(); ++k) {
            if (k > 0) os << ',';
            append_json_escaped(os, ordered_datums[k].second);
        }
        const XCAFDimTolObjects_GeomToleranceModifiersSequence xcaf_mods = obj->GetModifiers();
        os << "],\"material_requirement\":";
        append_json_escaped(os, xcaf_mat_req_name(obj->GetMaterialRequirementModifier()));
        os << ",\"zone_modifier\":";
        append_json_escaped(os, xcaf_zone_modif_name(obj->GetZoneModifier()));
        os << ",\"zone_modifier_value_mm\":" << finite_or_zero(obj->GetValueOfZoneModifier())
           << ",\"modifiers\":[";
        for (Standard_Integer mk = 1; mk <= xcaf_mods.Length(); ++mk) {
            if (mk > 1) os << ',';
            append_json_escaped(os, xcaf_geom_tol_modif_name(xcaf_mods.Value(mk)));
        }
        os << "],\"semantic_name\":";
        append_json_escaped(os, xcaf_hstring_to_std(obj->GetSemanticName()));
        os << ",\"face_ids\":";
        write_u32_vec(os, fids);
        os << '}';
    }
    os << ']';

    // Referenced XCAF face geometries (exact OCCT B-Rep properties in mm so downstream
    // PMI hydration matches faces strictly by 3D geometry rather than raw index assumptions).
    os << ",\"face_geometries\":[";
    bool first_fg = true;
    for (uint32_t fid : referenced_face_ids) {
        if (fid == 0 || static_cast<Standard_Integer>(fid) > face_map.Extent()) {
            continue;
        }
        const TopoDS_Face& face = TopoDS::Face(face_map(static_cast<Standard_Integer>(fid)));
        GProp_GProps fprops;
        BRepGProp::SurfaceProperties(face, fprops);
        const double area = finite_or_zero(std::abs(fprops.Mass()));
        const gp_Pnt cen = fprops.CentreOfMass();

        Bnd_Box fbox;
        BRepBndLib::AddOptimal(face, fbox, Standard_False, Standard_False);
        if (fbox.IsVoid()) {
            BRepBndLib::Add(face, fbox);
        }
        double bx0 = 0.0, by0 = 0.0, bz0 = 0.0, bx1 = 0.0, by1 = 0.0, bz1 = 0.0;
        if (!fbox.IsVoid()) {
            fbox.Get(bx0, by0, bz0, bx1, by1, bz1);
        }

        BRepAdaptor_Surface surf(face, Standard_False);
        std::string skind = "other";
        double nx = 0.0, ny = 0.0, nz = 0.0;
        double ox = finite_or_zero(cen.X()), oy = finite_or_zero(cen.Y()), oz = finite_or_zero(cen.Z());
        double radius_mm = 0.0;
        const bool reversed = (face.Orientation() == TopAbs_REVERSED);
        switch (surf.GetType()) {
            case GeomAbs_Plane: {
                skind = "plane";
                gp_Pln pln = surf.Plane();
                gp_Dir d = pln.Axis().Direction();
                if (reversed) d.Reverse();
                nx = finite_or_zero(d.X());
                ny = finite_or_zero(d.Y());
                nz = finite_or_zero(d.Z());
                gp_Pnt loc = pln.Location();
                ox = finite_or_zero(loc.X());
                oy = finite_or_zero(loc.Y());
                oz = finite_or_zero(loc.Z());
                break;
            }
            case GeomAbs_Cylinder: {
                skind = "cylinder";
                gp_Cylinder cyl = surf.Cylinder();
                gp_Dir d = cyl.Axis().Direction();
                nx = finite_or_zero(d.X());
                ny = finite_or_zero(d.Y());
                nz = finite_or_zero(d.Z());
                gp_Pnt loc = cyl.Location();
                ox = finite_or_zero(loc.X());
                oy = finite_or_zero(loc.Y());
                oz = finite_or_zero(loc.Z());
                radius_mm = finite_or_zero(cyl.Radius());
                break;
            }
            case GeomAbs_Cone: {
                skind = "cone";
                gp_Cone cone = surf.Cone();
                gp_Dir d = cone.Axis().Direction();
                nx = finite_or_zero(d.X());
                ny = finite_or_zero(d.Y());
                nz = finite_or_zero(d.Z());
                gp_Pnt loc = cone.Location();
                ox = finite_or_zero(loc.X());
                oy = finite_or_zero(loc.Y());
                oz = finite_or_zero(loc.Z());
                radius_mm = finite_or_zero(cone.RefRadius());
                break;
            }
            case GeomAbs_Sphere: {
                skind = "sphere";
                gp_Sphere sph = surf.Sphere();
                gp_Pnt loc = sph.Location();
                ox = finite_or_zero(loc.X());
                oy = finite_or_zero(loc.Y());
                oz = finite_or_zero(loc.Z());
                radius_mm = finite_or_zero(sph.Radius());
                break;
            }
            case GeomAbs_Torus: {
                skind = "torus";
                gp_Torus tor = surf.Torus();
                gp_Dir d = tor.Axis().Direction();
                nx = finite_or_zero(d.X());
                ny = finite_or_zero(d.Y());
                nz = finite_or_zero(d.Z());
                gp_Pnt loc = tor.Location();
                ox = finite_or_zero(loc.X());
                oy = finite_or_zero(loc.Y());
                oz = finite_or_zero(loc.Z());
                radius_mm = finite_or_zero(tor.MinorRadius());
                break;
            }
            case GeomAbs_BSplineSurface:
            case GeomAbs_BezierSurface:
                skind = "bspline";
                break;
            default:
                skind = "other";
                break;
        }

        if (!first_fg) os << ',';
        first_fg = false;
        os << "{\"face_id\":" << fid
           << ",\"surface_kind\":";
        append_json_escaped(os, skind);
        os << ",\"area_mm2\":" << area
           << ",\"centroid_mm\":[" << finite_or_zero(cen.X()) << ',' << finite_or_zero(cen.Y()) << ',' << finite_or_zero(cen.Z()) << ']'
           << ",\"normal\":[" << nx << ',' << ny << ',' << nz << ']'
           << ",\"radius_mm\":" << radius_mm
           << ",\"axis_origin_mm\":[" << ox << ',' << oy << ',' << oz << ']'
           << ",\"bbox_min_mm\":[" << finite_or_zero(bx0) << ',' << finite_or_zero(by0) << ',' << finite_or_zero(bz0) << ']'
           << ",\"bbox_max_mm\":[" << finite_or_zero(bx1) << ',' << finite_or_zero(by1) << ',' << finite_or_zero(bz1) << ']'
           << '}';
    }
    os << "]}";
    return os.str();
}

// =============================================================================
// v19.25 Gate A & Gate B: Exact f64 B-Rep Hole Analyzer & Direct Local Hole Editor
// =============================================================================

static inline double hole_point_to_line_dist(
    const gp_Pnt& p,
    const gp_Pnt& line_orig,
    const gp_Dir& line_dir) {
    gp_Vec rel(line_orig, p);
    gp_Vec ax(line_dir);
    gp_Vec perp = rel - ax * rel.Dot(ax);
    return perp.Magnitude();
}

static inline gp_Dir hole_canonicalize_dir(const gp_Dir& d) {
    double x = d.X();
    double y = d.Y();
    double z = d.Z();
    if (x < -1e-6 || (std::abs(x) <= 1e-6 && y < -1e-6) ||
        (std::abs(x) <= 1e-6 && std::abs(y) <= 1e-6 && z < 0.0)) {
        return gp_Dir(-x, -y, -z);
    }
    return gp_Dir(x, y, z);
}

static inline void hole_orthonormal_basis(const gp_Dir& z_dir, gp_Dir& x_dir, gp_Dir& y_dir) {
    gp_Vec zv(z_dir);
    gp_Vec ref = (std::abs(zv.X()) < 0.85) ? gp_Vec(1.0, 0.0, 0.0) : gp_Vec(0.0, 1.0, 0.0);
    gp_Vec xv = ref - zv * ref.Dot(zv);
    xv.Normalize();
    gp_Vec yv = zv.Crossed(xv);
    yv.Normalize();
    x_dir = gp_Dir(xv);
    y_dir = gp_Dir(yv);
}

static inline TopAbs_State hole_classify_pt(
    BRepClass3d_SolidClassifier& cls,
    const gp_Pnt& p,
    double tol = 1e-7) {
    try {
        cls.Perform(p, tol);
        return cls.State();
    } catch (const Standard_Failure&) {
        return TopAbs_UNKNOWN;
    } catch (...) {
        return TopAbs_UNKNOWN;
    }
}

static void hole_face_radial_and_axial_bounds(
    const TopoDS_Face& face,
    const gp_Pnt& axis_orig,
    const gp_Dir& axis_dir,
    double& out_r_min,
    double& out_r_max,
    double& out_t_min,
    double& out_t_max) {
    out_r_min = std::numeric_limits<double>::infinity();
    out_r_max = -std::numeric_limits<double>::infinity();
    out_t_min = std::numeric_limits<double>::infinity();
    out_t_max = -std::numeric_limits<double>::infinity();
    gp_Vec ax(axis_dir);

    auto accum = [&](const gp_Pnt& p) {
        if (!std::isfinite(p.X()) || !std::isfinite(p.Y()) || !std::isfinite(p.Z())) {
            return;
        }
        gp_Vec rel(axis_orig, p);
        double t = rel.Dot(ax);
        gp_Vec perp = rel - ax * t;
        double r = perp.Magnitude();
        if (std::isfinite(r) && std::isfinite(t)) {
            out_r_min = std::min(out_r_min, r);
            out_r_max = std::max(out_r_max, r);
            out_t_min = std::min(out_t_min, t);
            out_t_max = std::max(out_t_max, t);
        }
    };

    for (TopExp_Explorer vexp(face, TopAbs_VERTEX); vexp.More(); vexp.Next()) {
        accum(BRep_Tool::Pnt(TopoDS::Vertex(vexp.Current())));
    }
    for (TopExp_Explorer eexp(face, TopAbs_EDGE); eexp.More(); eexp.Next()) {
        const TopoDS_Edge& e = TopoDS::Edge(eexp.Current());
        if (BRep_Tool::Degenerated(e)) {
            continue;
        }
        try {
            BRepAdaptor_Curve ac(e);
            double cf = ac.FirstParameter();
            double cl = ac.LastParameter();
            if (!std::isfinite(cf) || !std::isfinite(cl)) {
                continue;
            }
            constexpr int kN = 12;
            for (int i = 0; i <= kN; ++i) {
                double u = cf + (cl - cf) * (static_cast<double>(i) / kN);
                accum(ac.Value(u));
            }
        } catch (const Standard_Failure&) {
        }
    }
    try {
        BRepAdaptor_Surface surf(face, Standard_True);
        double u0 = 0.0, u1 = 0.0, v0 = 0.0, v1 = 0.0;
        BRepTools::UVBounds(face, u0, u1, v0, v1);
        if (std::isfinite(u0) && std::isfinite(u1) && std::isfinite(v0) && std::isfinite(v1)) {
            BRepTopAdaptor_FClass2d fcls(face, Precision::PConfusion());
            for (int iu = 0; iu <= 4; ++iu) {
                double u = u0 + (u1 - u0) * (static_cast<double>(iu) / 4.0);
                for (int iv = 0; iv <= 4; ++iv) {
                    double v = v0 + (v1 - v0) * (static_cast<double>(iv) / 4.0);
                    TopAbs_State st = fcls.Perform(gp_Pnt2d(u, v), Standard_True);
                    if (st == TopAbs_IN || st == TopAbs_ON) {
                        accum(surf.Value(u, v));
                    }
                }
            }
        }
    } catch (const Standard_Failure&) {
    }
}

static bool hole_ray_box_slab(
    const gp_Pnt& orig,
    const gp_Dir& dir,
    const Bnd_Box& box,
    double& s_lo,
    double& s_hi) {
    if (box.IsVoid()) {
        return false;
    }
    double bmin[3], bmax[3];
    box.Get(bmin[0], bmin[1], bmin[2], bmax[0], bmax[1], bmax[2]);
    const double o[3] = {orig.X(), orig.Y(), orig.Z()};
    const double d[3] = {dir.X(), dir.Y(), dir.Z()};
    double tmin = -std::numeric_limits<double>::infinity();
    double tmax = std::numeric_limits<double>::infinity();
    for (int k = 0; k < 3; ++k) {
        if (std::abs(d[k]) < 1e-12) {
            if (o[k] < bmin[k] - 1e-4 || o[k] > bmax[k] + 1e-4) {
                return false;
            }
        } else {
            double inv = 1.0 / d[k];
            double t1 = (bmin[k] - 1e-4 - o[k]) * inv;
            double t2 = (bmax[k] + 1e-4 - o[k]) * inv;
            if (t1 > t2) {
                std::swap(t1, t2);
            }
            tmin = std::max(tmin, t1);
            tmax = std::min(tmax, t2);
            if (tmax < tmin) {
                return false;
            }
        }
    }
    s_lo = tmin;
    s_hi = tmax;
    return tmax > 1e-5;
}

static bool hole_measure_remaining_wall(
    const TopoDS_Solid& solid,
    const TopTools_IndexedMapOfShape& global_face_map,
    const std::set<uint32_t>& exclude_fids,
    BRepClass3d_SolidClassifier& cls,
    const gp_Pnt& bottom_pt,
    const gp_Dir& inward_dir,
    double bbox_diag,
    double& out_remaining_mm) {
    out_remaining_mm = 0.0;
    gp_Vec iv(inward_dir);
    auto pt_at = [&](double s) -> gp_Pnt {
        return gp_Pnt(
            bottom_pt.X() + s * iv.X(),
            bottom_pt.Y() + s * iv.Y(),
            bottom_pt.Z() + s * iv.Z());
    };

    // Confirm solid material exists immediately behind the bottom cap (down to 1 um webs).
    const double start_probes[3] = {5e-4, 2e-3, 1e-2};
    double s_in_verified = -1.0;
    for (double sp : start_probes) {
        if (hole_classify_pt(cls, pt_at(sp), 1e-7) == TopAbs_IN) {
            s_in_verified = sp;
            break;
        }
    }
    if (s_in_verified < 0.0) {
        return false;
    }

    std::vector<double> cands;
    cands.reserve(64);
    const double s_max = std::max(10.0, bbox_diag + 5.0);

    for (TopExp_Explorer fexp(solid, TopAbs_FACE); fexp.More(); fexp.Next()) {
        const TopoDS_Face& fj = TopoDS::Face(fexp.Current());
        int gidx = global_face_map.FindIndex(fj);
        if (gidx > 0 && exclude_fids.count(static_cast<uint32_t>(gidx)) > 0) {
            continue;
        }
        Bnd_Box fbox;
        BRepBndLib::Add(fj, fbox, Standard_False);
        double slo = 0.0, shi = 0.0;
        if (!hole_ray_box_slab(bottom_pt, inward_dir, fbox, slo, shi)) {
            continue;
        }
        try {
            BRepAdaptor_Surface sf(fj, Standard_True);
            if (sf.GetType() == GeomAbs_Plane) {
                gp_Pln pln = sf.Plane();
                gp_Vec pn(pln.Axis().Direction());
                double denom = pn.Dot(iv);
                if (std::abs(denom) > 1e-9) {
                    double s = gp_Vec(bottom_pt, pln.Location()).Dot(pn) / denom;
                    if (std::isfinite(s) && s > 1e-5 && s <= s_max) {
                        gp_Pnt hit = pt_at(s);
                        double u = 0.0, v = 0.0;
                        ElSLib::Parameters(pln, hit, u, v);
                        BRepTopAdaptor_FClass2d fcls(fj, 1e-6);
                        TopAbs_State fst = fcls.Perform(gp_Pnt2d(u, v), Standard_True);
                        if (fst == TopAbs_IN || fst == TopAbs_ON) {
                            cands.push_back(s);
                        }
                    }
                }
            } else {
                double a = std::max(1e-5, slo);
                double b = std::min(s_max, shi);
                if (b >= a) {
                    constexpr int kSub = 16;
                    for (int k = 0; k <= kSub; ++k) {
                        double sk = a + (b - a) * (static_cast<double>(k) / kSub);
                        if (sk > 1e-5) {
                            cands.push_back(sk);
                        }
                    }
                }
            }
        } catch (const Standard_Failure&) {
        }
    }
    cands.push_back(s_max);
    std::sort(cands.begin(), cands.end());

    // Deduplicate near-identical candidate distances (within 1e-6 mm).
    std::vector<double> uniq;
    uniq.reserve(cands.size());
    for (double s : cands) {
        if (uniq.empty() || s - uniq.back() > 1e-6) {
            uniq.push_back(s);
        }
    }

    auto bisect_exit = [&](double lo_in, double hi_out) -> double {
        double lo = lo_in;
        double hi = hi_out;
        for (int it = 0; it < 48; ++it) {
            double mid = 0.5 * (lo + hi);
            TopAbs_State st = hole_classify_pt(cls, pt_at(mid), 1e-7);
            if (st == TopAbs_IN) {
                lo = mid;
            } else {
                hi = mid;
            }
            if (hi - lo <= 1e-11) {
                break;
            }
        }
        return 0.5 * (lo + hi);
    };

    double s_prev_in = s_in_verified;
    for (size_t i = 0; i < uniq.size(); ++i) {
        double sc = uniq[i];
        if (sc <= s_prev_in + 1e-6) {
            continue;
        }
        // Check if sc itself is an exact exit boundary (solid just before, air just after).
        double before_step = std::min(1e-3, 0.25 * (sc - s_prev_in));
        double next_gap = (i + 1 < uniq.size()) ? (uniq[i + 1] - sc) : 1.0;
        double after_step = std::min(2e-3, 0.25 * next_gap);
        if (after_step < 1e-5) {
            after_step = 1e-5;
        }
        TopAbs_State st_before = hole_classify_pt(cls, pt_at(sc - before_step), 1e-7);
        if (st_before == TopAbs_OUT) {
            out_remaining_mm = bisect_exit(s_prev_in, sc - before_step);
            return out_remaining_mm > 0.0;
        }
        TopAbs_State st_after = hole_classify_pt(cls, pt_at(sc + after_step), 1e-7);
        if (st_before == TopAbs_IN && st_after == TopAbs_OUT) {
            // Check if sc itself is exact planar hit (within 1e-7) vs curved boundary inside [sc-before, sc+after].
            double refined = bisect_exit(sc - before_step, sc + after_step);
            out_remaining_mm = (std::abs(refined - sc) <= 1e-5) ? sc : refined;
            return out_remaining_mm > 0.0;
        }
        if (st_after == TopAbs_IN) {
            s_prev_in = sc + after_step;
        } else if (st_after == TopAbs_OUT) {
            out_remaining_mm = bisect_exit(s_prev_in, sc + after_step);
            return out_remaining_mm > 0.0;
        }
    }
    return false;
}

static rust::Vec<BrepHoleFfi> analyze_brep_holes_f64_unlocked(const TopoDS_Shape& shape) {
    rust::Vec<BrepHoleFfi> results;
    if (shape.IsNull()) {
        return results;
    }

    TopTools_IndexedMapOfShape face_map, solid_map, shell_map;
    TopExp::MapShapes(shape, TopAbs_FACE, face_map);
    TopExp::MapShapes(shape, TopAbs_SOLID, solid_map);
    TopExp::MapShapes(shape, TopAbs_SHELL, shell_map);

    const uint32_t n_faces = safe_map_extent(face_map);
    const uint32_t solid_count = safe_map_extent(solid_map);
    if (n_faces == 0) {
        return results;
    }

    uint32_t open_shell_count = 0;
    for (int i = 1; i <= shell_map.Extent(); ++i) {
        if (!BRep_Tool::IsClosed(shell_map(i))) {
            ++open_shell_count;
        }
    }
    bool brep_valid = false;
    try {
        brep_valid = (BRepCheck_Analyzer(shape, Standard_True).IsValid() == Standard_True);
    } catch (...) {
        brep_valid = false;
    }

    std::vector<uint32_t> face_to_solid(static_cast<size_t>(n_faces) + 1, UINT32_MAX);
    std::vector<bool> face_non_manifold(static_cast<size_t>(n_faces) + 1, false);
    std::vector<double> solid_bbox_diag(static_cast<size_t>(solid_count), 100.0);
    std::vector<std::unique_ptr<BRepClass3d_SolidClassifier>> solid_classifiers;
    solid_classifiers.reserve(static_cast<size_t>(solid_count));

    for (uint32_t si = 0; si < solid_count; ++si) {
        const TopoDS_Solid& sol = TopoDS::Solid(solid_map(static_cast<int>(si) + 1));
        Bnd_Box sb;
        BRepBndLib::Add(sol, sb, Standard_False);
        if (!sb.IsVoid()) {
            double x0, y0, z0, x1, y1, z1;
            sb.Get(x0, y0, z0, x1, y1, z1);
            double d = std::sqrt((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0) + (z1 - z0) * (z1 - z0));
            if (std::isfinite(d) && d > 1e-3) {
                solid_bbox_diag[si] = d;
            }
        }
        solid_classifiers.push_back(std::make_unique<BRepClass3d_SolidClassifier>(sol));
        for (TopExp_Explorer fexp(sol, TopAbs_FACE); fexp.More(); fexp.Next()) {
            int gidx = face_map.FindIndex(fexp.Current());
            if (gidx >= 1 && static_cast<uint32_t>(gidx) <= n_faces) {
                uint32_t& slot = face_to_solid[static_cast<size_t>(gidx)];
                if (slot == UINT32_MAX) {
                    slot = si;
                } else if (slot != si) {
                    face_non_manifold[static_cast<size_t>(gidx)] = true;
                }
            }
        }
    }

    // Build exact B-Rep edge->face incidence map & per-face neighbor map.
    TopTools_IndexedDataMapOfShapeListOfShape edge_face_map;
    TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, edge_face_map);

    struct EdgeIncident {
        int edge_index;
        std::vector<uint32_t> face_ids;
    };
    std::vector<EdgeIncident> all_edges;
    all_edges.reserve(static_cast<size_t>(edge_face_map.Extent()));
    std::vector<std::vector<uint32_t>> adj_faces(static_cast<size_t>(n_faces) + 1);
    std::vector<std::vector<int>> face_edge_indices(static_cast<size_t>(n_faces) + 1);
    std::map<std::pair<uint32_t, uint32_t>, std::vector<int>> shared_edges;

    for (int ei = 1; ei <= edge_face_map.Extent(); ++ei) {
        const TopoDS_Edge& e = TopoDS::Edge(edge_face_map.FindKey(ei));
        if (BRep_Tool::Degenerated(e)) {
            continue;
        }
        const TopTools_ListOfShape& flist = edge_face_map.FindFromIndex(ei);
        std::vector<uint32_t> fids;
        for (TopTools_ListOfShape::Iterator it(flist); it.More(); it.Next()) {
            int fidx = face_map.FindIndex(it.Value());
            if (fidx >= 1 && static_cast<uint32_t>(fidx) <= n_faces) {
                uint32_t ufid = static_cast<uint32_t>(fidx);
                if (std::find(fids.begin(), fids.end(), ufid) == fids.end()) {
                    fids.push_back(ufid);
                }
            }
        }
        if (fids.size() > 2) {
            for (uint32_t f : fids) {
                face_non_manifold[f] = true;
            }
        }
        for (uint32_t f : fids) {
            face_edge_indices[f].push_back(ei);
        }
        for (size_t a = 0; a < fids.size(); ++a) {
            for (size_t b = a + 1; b < fids.size(); ++b) {
                uint32_t fa = fids[a];
                uint32_t fb = fids[b];
                if (std::find(adj_faces[fa].begin(), adj_faces[fa].end(), fb) == adj_faces[fa].end()) {
                    adj_faces[fa].push_back(fb);
                }
                if (std::find(adj_faces[fb].begin(), adj_faces[fb].end(), fa) == adj_faces[fb].end()) {
                    adj_faces[fb].push_back(fa);
                }
                auto key = (fa < fb) ? std::make_pair(fa, fb) : std::make_pair(fb, fa);
                shared_edges[key].push_back(ei);
            }
        }
        all_edges.push_back({ei, std::move(fids)});
    }

    // Collect every internal cylindrical face in exact f64.
    struct CylFaceRec {
        uint32_t face_id = 0;
        uint32_t solid_index = UINT32_MAX;
        gp_Cylinder cyl;
        gp_Pnt axis_mid;
        gp_Dir axis_dir; // canonicalized
        double radius = 0.0;
        double umin = 0.0, umax = 0.0, vmin = 0.0, vmax = 0.0;
        double t_lo = 0.0, t_hi = 0.0; // along axis_dir relative to axis_mid (so [-span/2, +span/2])
        double area = 0.0;
        bool is_blend_fillet = false;
    };

    std::vector<CylFaceRec> cyl_faces;
    std::vector<int> face_to_cyl_idx(static_cast<size_t>(n_faces) + 1, -1);

    for (uint32_t fid = 1; fid <= n_faces; ++fid) {
        const TopoDS_Face& face = TopoDS::Face(face_map(static_cast<int>(fid)));
        try {
            BRepAdaptor_Surface surf(face, Standard_True);
            if (surf.GetType() != GeomAbs_Cylinder) {
                continue;
            }
            gp_Cylinder cyl = surf.Cylinder();
            double R = cyl.Radius();
            if (!std::isfinite(R) || R < 0.25) {
                continue;
            }
            double umin = 0.0, umax = 0.0, vmin = 0.0, vmax = 0.0;
            BRepTools::UVBounds(face, umin, umax, vmin, vmax);
            if (!std::isfinite(umin) || !std::isfinite(umax) ||
                !std::isfinite(vmin) || !std::isfinite(vmax) ||
                (vmax - vmin) < 0.05) {
                continue;
            }

            // Evaluate exact f64 concavity (is_internal) at a verified interior (u, v) point.
            gp_Pnt cyl_loc = cyl.Location();
            gp_Dir raw_dir = cyl.Axis().Direction();
            gp_Vec raw_ax(raw_dir);
            double eval_u = 0.5 * (umin + umax);
            double eval_v = 0.5 * (vmin + vmax);
            try {
                BRepTopAdaptor_FClass2d fcls(face, Precision::PConfusion());
                bool found_in = false;
                const double fracs[3] = {0.5, 0.25, 0.75};
                for (double fv : fracs) {
                    for (double fu : fracs) {
                        double tu = umin + (umax - umin) * fu;
                        double tv = vmin + (vmax - vmin) * fv;
                        if (fcls.Perform(gp_Pnt2d(tu, tv), Standard_True) == TopAbs_IN) {
                            eval_u = tu;
                            eval_v = tv;
                            found_in = true;
                            break;
                        }
                    }
                    if (found_in) break;
                }
            } catch (const Standard_Failure&) {
            }

            gp_Pnt pt_mid;
            gp_Vec du, dv;
            surf.D1(eval_u, eval_v, pt_mid, du, dv);
            gp_Vec n_surf = du.Crossed(dv);
            if (face.Orientation() == TopAbs_REVERSED) {
                n_surf.Reverse();
            }
            gp_Vec rel(cyl_loc, pt_mid);
            gp_Vec radial = rel - raw_ax * rel.Dot(raw_ax);
            if (n_surf.Magnitude() <= 1e-12 || radial.Magnitude() <= 1e-12) {
                continue;
            }
            bool is_internal = (n_surf.Dot(radial) < 0.0);
            if (!is_internal) {
                continue;
            }

            gp_Dir canon_dir = hole_canonicalize_dir(raw_dir);
            double r_lo = 0.0, r_hi = 0.0, t0 = 0.0, t1 = 0.0;
            hole_face_radial_and_axial_bounds(face, cyl_loc, canon_dir, r_lo, r_hi, t0, t1);
            if (!std::isfinite(t0) || !std::isfinite(t1) || (t1 - t0) < 0.05) {
                continue;
            }
            double t_mid = 0.5 * (t0 + t1);
            gp_Vec cv(canon_dir);
            gp_Pnt axis_mid(
                cyl_loc.X() + cv.X() * t_mid,
                cyl_loc.Y() + cv.Y() * t_mid,
                cyl_loc.Z() + cv.Z() * t_mid);

            GProp_GProps sprops;
            BRepGProp::SurfaceProperties(face, sprops);
            double area = std::isfinite(sprops.Mass()) ? std::abs(sprops.Mass()) : 0.0;

            // Detect genuine small-angle concave corner blend fillets (e.g. ~90 deg tangent
            // pocket corner fillets) so they are not misclassified as holes, while preserving
            // 180 deg partial-cylinder cutouts (A5c) and all >= 150 deg partial bores!
            double u_span_deg = std::min(360.0, std::abs(umax - umin) * (180.0 / M_PI));
            bool is_blend_fillet = false;
            if (R <= 25.0 && u_span_deg < 150.0) {
                std::vector<gp_Vec> side_dirs;
                bool has_tangent_axial_edge = false;
                for (uint32_t nb_id : adj_faces[fid]) {
                    const TopoDS_Face& nb = TopoDS::Face(face_map(static_cast<int>(nb_id)));
                    try {
                        BRepAdaptor_Surface nbs(nb, Standard_True);
                        if (nbs.GetType() == GeomAbs_Plane) {
                            gp_Dir nn = planar_face_outward_normal(nb, nbs);
                            if (std::abs(gp_Vec(nn).Dot(cv)) < 0.85) {
                                side_dirs.push_back(gp_Vec(nn));
                                // Check G1 tangency along shared edge with this plane.
                                auto key = (fid < nb_id) ? std::make_pair(fid, nb_id) : std::make_pair(nb_id, fid);
                                auto it = shared_edges.find(key);
                                if (it != shared_edges.end()) {
                                    for (int ei : it->second) {
                                        const TopoDS_Edge& se = TopoDS::Edge(edge_face_map.FindKey(ei));
                                        BRepAdaptor_Curve ac(se);
                                        double emid = 0.5 * (ac.FirstParameter() + ac.LastParameter());
                                        gp_Pnt ep = ac.Value(emid);
                                        double eu = 0.0, ev = 0.0;
                                        ElSLib::Parameters(cyl, ep, eu, ev);
                                        gp_Pnt dp;
                                        gp_Vec edu, edv;
                                        surf.D1(eu, ev, dp, edu, edv);
                                        gp_Vec cn = edu.Crossed(edv);
                                        if (face.Orientation() == TopAbs_REVERSED) cn.Reverse();
                                        if (cn.Magnitude() > 1e-12) {
                                            cn.Normalize();
                                            if (std::abs(cn.Dot(gp_Vec(nn))) > 0.985) {
                                                has_tangent_axial_edge = true;
                                            }
                                        }
                                    }
                                }
                            }
                        } else if (nbs.GetType() == GeomAbs_Cylinder) {
                            gp_Cylinder nc = nbs.Cylinder();
                            if (std::abs(gp_Vec(nc.Axis().Direction()).Dot(cv)) < 0.85) {
                                side_dirs.push_back(gp_Vec(nc.Axis().Direction()));
                            }
                        }
                    } catch (const Standard_Failure&) {
                    }
                }
                bool distinct_sides = false;
                for (size_t a = 0; a < side_dirs.size() && !distinct_sides; ++a) {
                    for (size_t b = a + 1; b < side_dirs.size(); ++b) {
                        if (std::abs(side_dirs[a].Dot(side_dirs[b])) < 0.96) {
                            distinct_sides = true;
                            break;
                        }
                    }
                }
                if (distinct_sides && has_tangent_axial_edge) {
                    is_blend_fillet = true;
                }
            }

            CylFaceRec rec;
            rec.face_id = fid;
            rec.solid_index = face_to_solid[fid];
            rec.cyl = cyl;
            rec.axis_mid = axis_mid;
            rec.axis_dir = canon_dir;
            rec.radius = R;
            rec.umin = umin;
            rec.umax = umax;
            rec.vmin = vmin;
            rec.vmax = vmax;
            rec.t_lo = t0 - t_mid;
            rec.t_hi = t1 - t_mid;
            rec.area = area;
            rec.is_blend_fillet = is_blend_fillet;

            face_to_cyl_idx[fid] = static_cast<int>(cyl_faces.size());
            cyl_faces.push_back(rec);
        } catch (const Standard_Failure&) {
        }
    }

    if (cyl_faces.empty()) {
        return results;
    }

    // Union-Find grouping ONLY across shared internal coaxial cylinder-cylinder B-Rep edges
    // within strict < 5 um tolerance (|r_a - r_b| <= 1e-3, axis_dist <= 1e-3, |dot| >= 1-1e-8)
    // AND verified void continuity (TopAbs_OUT, never bridging across TopAbs_IN solid webs!).
    const size_t nc = cyl_faces.size();
    std::vector<size_t> uf_parent(nc);
    for (size_t i = 0; i < nc; ++i) uf_parent[i] = i;
    std::function<size_t(size_t)> uf_find = [&](size_t x) -> size_t {
        while (uf_parent[x] != x) {
            uf_parent[x] = uf_parent[uf_parent[x]];
            x = uf_parent[x];
        }
        return x;
    };
    auto uf_union = [&](size_t a, size_t b) {
        size_t ra = uf_find(a);
        size_t rb = uf_find(b);
        if (ra != rb) uf_parent[rb] = ra;
    };

    for (size_t i = 0; i < nc; ++i) {
        const auto& a = cyl_faces[i];
        if (a.is_blend_fillet) continue;
        for (size_t j = i + 1; j < nc; ++j) {
            const auto& b = cyl_faces[j];
            if (b.is_blend_fillet) continue;
            if (a.solid_index != b.solid_index) continue;

            // Strict < 5 um geometric equality in f64 (1 um radius, 1 um axis, 1e-8 cos angle).
            if (std::abs(a.radius - b.radius) > 1e-3) continue;
            if (std::abs(gp_Vec(a.axis_dir).Dot(gp_Vec(b.axis_dir))) < 1.0 - 1e-8) continue;
            if (hole_point_to_line_dist(b.axis_mid, a.axis_mid, a.axis_dir) > 1e-3) continue;
            if (hole_point_to_line_dist(a.axis_mid, b.axis_mid, b.axis_dir) > 1e-3) continue;

            // Require a direct shared non-degenerate B-Rep edge lying on the shared cylinder surface.
            auto key = (a.face_id < b.face_id)
                ? std::make_pair(a.face_id, b.face_id)
                : std::make_pair(b.face_id, a.face_id);
            auto it = shared_edges.find(key);
            if (it == shared_edges.end() || it->second.empty()) {
                continue;
            }
            bool valid_seam_edge = false;
            double r_avg = 0.5 * (a.radius + b.radius);
            for (int ei : it->second) {
                const TopoDS_Edge& se = TopoDS::Edge(edge_face_map.FindKey(ei));
                try {
                    BRepAdaptor_Curve ac(se);
                    double cf = ac.FirstParameter();
                    double cl = ac.LastParameter();
                    if (!std::isfinite(cf) || !std::isfinite(cl) || std::abs(cl - cf) <= 1e-9) {
                        continue;
                    }
                    bool on_cyl = true;
                    for (int k = 0; k <= 4; ++k) {
                        double u = cf + (cl - cf) * (static_cast<double>(k) / 4.0);
                        double rd = hole_point_to_line_dist(ac.Value(u), a.axis_mid, a.axis_dir);
                        if (std::abs(rd - r_avg) > 2e-3) {
                            on_cyl = false;
                            break;
                        }
                    }
                    if (on_cyl) {
                        valid_seam_edge = true;
                        break;
                    }
                } catch (const Standard_Failure&) {
                }
            }
            if (!valid_seam_edge) {
                continue;
            }

            // Cross-check axial void continuity along the hole axis with SolidClassifier:
            // must NEVER connect two cavities separated by TopAbs_IN solid material!
            bool void_ok = true;
            if (a.solid_index < solid_count) {
                auto& cls = *solid_classifiers[a.solid_index];
                gp_Vec av(a.axis_dir);
                double ta_lo = a.t_lo;
                double ta_hi = a.t_hi;
                double b_shift = gp_Vec(a.axis_mid, b.axis_mid).Dot(av);
                double tb_lo = b_shift + b.t_lo;
                double tb_hi = b_shift + b.t_hi;
                double t_all_lo = std::min(ta_lo, tb_lo);
                double t_all_hi = std::max(ta_hi, tb_hi);
                double span = t_all_hi - t_all_lo;
                double eps = std::min(1e-2, 0.05 * span);
                if (span > 2.0 * eps) {
                    constexpr int kSamples = 9;
                    for (int s = 0; s < kSamples; ++s) {
                        double frac = static_cast<double>(s) / static_cast<double>(kSamples - 1);
                        double t = (t_all_lo + eps) + frac * (span - 2.0 * eps);
                        gp_Pnt p(
                            a.axis_mid.X() + t * av.X(),
                            a.axis_mid.Y() + t * av.Y(),
                            a.axis_mid.Z() + t * av.Z());
                        TopAbs_State st = hole_classify_pt(cls, p, 1e-7);
                        if (st != TopAbs_OUT) {
                            void_ok = false;
                            break;
                        }
                    }
                }
            }
            if (void_ok) {
                uf_union(i, j);
            }
        }
    }

    // Collect connected groups.
    std::map<size_t, std::vector<size_t>> groups;
    for (size_t i = 0; i < nc; ++i) {
        if (cyl_faces[i].is_blend_fillet) continue;
        groups[uf_find(i)].push_back(i);
    }

    enum class EndCapKind {
        Open,
        Flat,
        Conical,
        RoundedSphere,
        FilletedFlat,
        UnknownClosed
    };
    struct EndAnalysis {
        EndCapKind kind = EndCapKind::Open;
        double t_cap = 0.0; // along canonical dir_grp relative to origin_grp
        std::vector<uint32_t> cap_face_ids;
        bool has_end_blend = false; // outward fillet/chamfer on entry/exit
        bool clean_planar_open = false;
        bool has_stepped_coaxial = false;
    };

    for (const auto& kv : groups) {
        const auto& members = kv.second;
        if (members.empty()) continue;

        const CylFaceRec& ref_c = cyl_faces[members[0]];
        const uint32_t solid_idx = ref_c.solid_index;
        const gp_Dir dir_grp = ref_c.axis_dir;
        const gp_Vec dv_grp(dir_grp);
        gp_Dir x_grp, y_grp;
        hole_orthonormal_basis(dir_grp, x_grp, y_grp);
        const gp_Vec xv_grp(x_grp);
        const gp_Vec yv_grp(y_grp);

        // Area-weighted f64 radius & exact axis origin.
        double r_sum = 0.0, w_sum = 0.0;
        double ax_x = 0.0, ax_y = 0.0, ax_z = 0.0;
        std::vector<uint32_t> wall_fids;
        std::set<uint32_t> wall_set;
        bool group_non_manifold = false;
        for (size_t idx : members) {
            const auto& c = cyl_faces[idx];
            double w = std::max(c.area, 1e-6);
            r_sum += c.radius * w;
            w_sum += w;
            ax_x += c.axis_mid.X() * w;
            ax_y += c.axis_mid.Y() * w;
            ax_z += c.axis_mid.Z() * w;
            wall_fids.push_back(c.face_id);
            wall_set.insert(c.face_id);
            if (face_non_manifold[c.face_id]) {
                group_non_manifold = true;
            }
        }
        std::sort(wall_fids.begin(), wall_fids.end());
        wall_fids.erase(std::unique(wall_fids.begin(), wall_fids.end()), wall_fids.end());

        const double R_grp = (w_sum > 0.0) ? (r_sum / w_sum) : ref_c.radius;
        const gp_Pnt origin_grp(ax_x / w_sum, ax_y / w_sum, ax_z / w_sum);

        double t_min = std::numeric_limits<double>::infinity();
        double t_max = -std::numeric_limits<double>::infinity();
        for (uint32_t wfid : wall_fids) {
            double rl = 0.0, rh = 0.0, tl = 0.0, th = 0.0;
            hole_face_radial_and_axial_bounds(
                TopoDS::Face(face_map(static_cast<int>(wfid))),
                origin_grp,
                dir_grp,
                rl,
                rh,
                tl,
                th);
            t_min = std::min(t_min, tl);
            t_max = std::max(t_max, th);
        }
        if (!std::isfinite(t_min) || !std::isfinite(t_max)) {
            continue;
        }
        const double cyl_depth = t_max - t_min;
        if (cyl_depth < 0.15) {
            continue;
        }

        auto pt_on_axis = [&](double t) -> gp_Pnt {
            return gp_Pnt(
                origin_grp.X() + t * dv_grp.X(),
                origin_grp.Y() + t * dv_grp.Y(),
                origin_grp.Z() + t * dv_grp.Z());
        };

        // 1. Exact trimmed circumferential angular coverage across 6 interior axial levels.
        struct WallClassifier {
            gp_Cylinder cyl;
            double umin, umax, vmin, vmax;
            std::unique_ptr<BRepTopAdaptor_FClass2d> fcls;
        };
        std::vector<WallClassifier> wall_cls;
        wall_cls.reserve(wall_fids.size());
        for (uint32_t wfid : wall_fids) {
            const auto& c = cyl_faces[static_cast<size_t>(face_to_cyl_idx[wfid])];
            const TopoDS_Face& wf = TopoDS::Face(face_map(static_cast<int>(wfid)));
            wall_cls.push_back({
                c.cyl,
                c.umin,
                c.umax,
                c.vmin,
                c.vmax,
                std::make_unique<BRepTopAdaptor_FClass2d>(wf, 1e-5)});
        }

        constexpr int kBins = 360;
        const double level_fracs[6] = {0.08, 0.26, 0.44, 0.56, 0.74, 0.92};
        double min_slice_cov_deg = 360.0;
        double max_slice_cov_deg = 0.0;
        for (double lf : level_fracs) {
            double t_lv = t_min + lf * cyl_depth;
            int covered = 0;
            for (int b = 0; b < kBins; ++b) {
                double ang = (static_cast<double>(b) + 0.5) * (2.0 * M_PI / kBins);
                double ca = std::cos(ang);
                double sa = std::sin(ang);
                gp_Pnt pw(
                    origin_grp.X() + R_grp * (ca * xv_grp.X() + sa * yv_grp.X()) + t_lv * dv_grp.X(),
                    origin_grp.Y() + R_grp * (ca * xv_grp.Y() + sa * yv_grp.Y()) + t_lv * dv_grp.Y(),
                    origin_grp.Z() + R_grp * (ca * xv_grp.Z() + sa * yv_grp.Z()) + t_lv * dv_grp.Z());
                bool hit = false;
                for (auto& wc : wall_cls) {
                    double uf = 0.0, vf = 0.0;
                    ElSLib::Parameters(wc.cyl, pw, uf, vf);
                    if (vf < wc.vmin - 1e-3 || vf > wc.vmax + 1e-3) {
                        continue;
                    }
                    // Shift periodic U into [umin, umax].
                    while (uf < wc.umin - 1e-3) uf += 2.0 * M_PI;
                    while (uf > wc.umax + 1e-3) uf -= 2.0 * M_PI;
                    if (uf < wc.umin - 1e-3 || uf > wc.umax + 1e-3) {
                        continue;
                    }
                    try {
                        TopAbs_State st = wc.fcls->Perform(gp_Pnt2d(uf, vf), Standard_True);
                        if (st == TopAbs_IN || st == TopAbs_ON) {
                            hit = true;
                            break;
                        }
                    } catch (const Standard_Failure&) {
                    }
                }
                if (hit) {
                    ++covered;
                }
            }
            double cov = (static_cast<double>(covered) * 360.0) / static_cast<double>(kBins);
            min_slice_cov_deg = std::min(min_slice_cov_deg, cov);
            max_slice_cov_deg = std::max(max_slice_cov_deg, cov);
        }
        const double coverage_deg = min_slice_cov_deg;

        // 2. Inspect external boundary edges of the cylindrical wall group:
        //    classify end-adjacent faces at LOW (t_min) and HIGH (t_max) and detect
        //    lateral/cross-hole intersections or direct stepped-cylinder edges!
        std::set<uint32_t> low_adj_fids, high_adj_fids;
        bool has_cross_hole_intersection = false;
        bool has_direct_stepped_cyl = false;
        const double v_tol = std::max(5e-3, 1e-3 * cyl_depth);

        for (uint32_t wfid : wall_fids) {
            for (int ei : face_edge_indices[wfid]) {
                const TopTools_ListOfShape& flist = edge_face_map.FindFromIndex(ei);
                std::vector<uint32_t> ext_nbs;
                for (TopTools_ListOfShape::Iterator it(flist); it.More(); it.Next()) {
                    int fidx = face_map.FindIndex(it.Value());
                    if (fidx >= 1 && static_cast<uint32_t>(fidx) <= n_faces) {
                        uint32_t nbf = static_cast<uint32_t>(fidx);
                        if (wall_set.count(nbf) == 0 &&
                            std::find(ext_nbs.begin(), ext_nbs.end(), nbf) == ext_nbs.end()) {
                            ext_nbs.push_back(nbf);
                        }
                    }
                }
                if (ext_nbs.empty()) {
                    // Internal seam edge (between two wall faces in this group, or cylinder 2pi seam).
                    continue;
                }
                const TopoDS_Edge& e = TopoDS::Edge(edge_face_map.FindKey(ei));
                double e_tmin = std::numeric_limits<double>::infinity();
                double e_tmax = -std::numeric_limits<double>::infinity();
                try {
                    BRepAdaptor_Curve ac(e);
                    double cf = ac.FirstParameter();
                    double cl = ac.LastParameter();
                    if (std::isfinite(cf) && std::isfinite(cl)) {
                        for (int k = 0; k <= 8; ++k) {
                            double u = cf + (cl - cf) * (static_cast<double>(k) / 8.0);
                            double te = gp_Vec(origin_grp, ac.Value(u)).Dot(dv_grp);
                            e_tmin = std::min(e_tmin, te);
                            e_tmax = std::max(e_tmax, te);
                        }
                    }
                } catch (const Standard_Failure&) {
                }

                const bool at_low = (std::abs(e_tmin - t_min) <= v_tol && std::abs(e_tmax - t_min) <= v_tol);
                const bool at_high = (std::abs(e_tmin - t_max) <= v_tol && std::abs(e_tmax - t_max) <= v_tol);
                for (uint32_t nbf : ext_nbs) {
                    int oc = face_to_cyl_idx[nbf];
                    if (oc >= 0 && !cyl_faces[static_cast<size_t>(oc)].is_blend_fillet) {
                        const auto& other = cyl_faces[static_cast<size_t>(oc)];
                        if (other.solid_index == solid_idx) {
                            double ddot = std::abs(gp_Vec(other.axis_dir).Dot(dv_grp));
                            double adist = hole_point_to_line_dist(other.axis_mid, origin_grp, dir_grp);
                            if (ddot > 0.99 && adist < R_grp + other.radius + 1e-2) {
                                has_direct_stepped_cyl = true;
                            } else {
                                has_cross_hole_intersection = true;
                            }
                        }
                    }
                    if (at_low) {
                        low_adj_fids.insert(nbf);
                    } else if (at_high) {
                        high_adj_fids.insert(nbf);
                    } else if (e_tmax > t_min + v_tol && e_tmin < t_max - v_tol) {
                        // Lateral/interior trim curve strictly inside axial span (cross-hole, slot, notch).
                        has_cross_hole_intersection = true;
                    }
                }
            }
        }

        // 3. Analyze each end (LOW: t_end=t_min, out_dir=-dir_grp; HIGH: t_end=t_max, out_dir=+dir_grp).
        auto analyze_end = [&](double t_end, const gp_Dir& out_dir, const std::set<uint32_t>& end_nbs) -> EndAnalysis {
            EndAnalysis ea;
            ea.t_cap = t_end;
            gp_Vec out_v(out_dir);
            gp_Vec in_v = -out_v;
            gp_Pnt p_end = pt_on_axis(t_end);
            const double out_sign = (out_v.Dot(dv_grp) >= 0.0) ? 1.0 : -1.0;

            // Check 1-hop stepped/coaxial-offset neighbor cylinders across end faces.
            for (uint32_t nbf : end_nbs) {
                const TopoDS_Face& nbf_face = TopoDS::Face(face_map(static_cast<int>(nbf)));
                try {
                    BRepAdaptor_Surface nbs(nbf_face, Standard_True);
                    if (nbs.GetType() == GeomAbs_Plane || nbs.GetType() == GeomAbs_Cone) {
                        for (uint32_t hop2 : adj_faces[nbf]) {
                            if (hop2 == nbf || wall_set.count(hop2) > 0) continue;
                            int oc = face_to_cyl_idx[hop2];
                            if (oc < 0) continue;
                            const auto& other = cyl_faces[static_cast<size_t>(oc)];
                            if (other.is_blend_fillet || other.solid_index != solid_idx) continue;
                            double ddot = std::abs(gp_Vec(other.axis_dir).Dot(dv_grp));
                            if (ddot < 0.99) continue;
                            double adist = hole_point_to_line_dist(other.axis_mid, origin_grp, dir_grp);
                            double axial_side = gp_Vec(p_end, other.axis_mid).Dot(out_v);
                            if (adist < R_grp + other.radius + 1e-2 && axial_side > 1e-4) {
                                ea.has_stepped_coaxial = true;
                            }
                        }
                    }
                } catch (const Standard_Failure&) {
                }
            }

            // Probe SolidClassifier immediately behind t_end along out_dir.
            bool solid_behind_end = false;
            bool air_behind_end = false;
            if (solid_idx < solid_count) {
                auto& cls = *solid_classifiers[solid_idx];
                const double d_probes[3] = {5e-4, 2e-3, 2e-2};
                for (double dp : d_probes) {
                    gp_Pnt pp(p_end.X() + dp * out_v.X(), p_end.Y() + dp * out_v.Y(), p_end.Z() + dp * out_v.Z());
                    TopAbs_State st = hole_classify_pt(cls, pp, 1e-7);
                    if (st == TopAbs_IN) {
                        solid_behind_end = true;
                        break;
                    } else if (st == TopAbs_OUT) {
                        air_behind_end = true;
                        break;
                    }
                }
            }

            // Inspect adjacent end faces for Flat / Spherical / Conical / Toroidal-Fillet bottom caps
            // or outward entry blends / clean planar entry.
            std::vector<uint32_t> flat_caps;
            std::vector<uint32_t> sphere_caps;
            double sphere_apex_t = t_end;
            std::vector<uint32_t> cone_caps;
            double cone_apex_t = t_end;
            std::vector<uint32_t> inward_torus_fids;
            std::vector<uint32_t> torus_floor_fids;
            double torus_floor_t = t_end;
            bool all_nbs_clean_planar_open = !end_nbs.empty();

            for (uint32_t nbf : end_nbs) {
                const TopoDS_Face& nbf_face = TopoDS::Face(face_map(static_cast<int>(nbf)));
                try {
                    BRepAdaptor_Surface nbs(nbf_face, Standard_True);
                    GeomAbs_SurfaceType stype = nbs.GetType();
                    double rl = 0.0, rh = 0.0, tl = 0.0, th = 0.0;
                    hole_face_radial_and_axial_bounds(nbf_face, origin_grp, dir_grp, rl, rh, tl, th);

                    if (stype == GeomAbs_Plane) {
                        gp_Dir pn = planar_face_outward_normal(nbf_face, nbs);
                        double dot_in = gp_Vec(pn).Dot(in_v);
                        double dot_out = gp_Vec(pn).Dot(out_v);
                        double plane_t = gp_Vec(origin_grp, nbs.Plane().Location()).Dot(dv_grp);
                        bool at_end_plane = (std::abs(plane_t - t_end) <= std::max(1e-2, 1e-3 * R_grp));
                        bool fits_inside = std::isfinite(rh) && (rh <= R_grp + std::max(0.05, 0.02 * R_grp));

                        if (dot_in > 0.995 && at_end_plane && fits_inside && solid_behind_end) {
                            flat_caps.push_back(nbf);
                            all_nbs_clean_planar_open = false;
                        } else if (dot_out > 0.999 && at_end_plane) {
                            // Clean orthogonal exterior entry/exit plane.
                        } else {
                            all_nbs_clean_planar_open = false;
                        }
                    } else if (stype == GeomAbs_Sphere) {
                        all_nbs_clean_planar_open = false;
                        gp_Sphere sph = nbs.Sphere();
                        gp_Pnt sc = sph.Location();
                        double sr = sph.Radius();
                        if (hole_point_to_line_dist(sc, origin_grp, dir_grp) <= std::max(0.05, 0.05 * R_grp) &&
                            std::isfinite(sr) && sr >= 0.5 * R_grp) {
                            // Verify concavity: outward solid normal points toward sphere center.
                            double u0, u1, v0, v1;
                            BRepTools::UVBounds(nbf_face, u0, u1, v0, v1);
                            gp_Pnt sp;
                            gp_Vec sdu, sdv;
                            nbs.D1(0.5 * (u0 + u1), 0.5 * (v0 + v1), sp, sdu, sdv);
                            gp_Vec sn = sdu.Crossed(sdv);
                            if (nbf_face.Orientation() == TopAbs_REVERSED) sn.Reverse();
                            bool concave = (sn.Magnitude() > 1e-12 && sn.Dot(gp_Vec(sp, sc)) > 0.0);
                            if (concave) {
                                gp_Pnt pole(
                                    sc.X() + sr * out_v.X(),
                                    sc.Y() + sr * out_v.Y(),
                                    sc.Z() + sr * out_v.Z());
                                double t_pole = gp_Vec(origin_grp, pole).Dot(dv_grp);
                                if ((t_pole - t_end) * out_sign > 1e-3) {
                                    // Verify solid material exists behind the spherical apex.
                                    bool solid_behind_pole = true;
                                    if (solid_idx < solid_count) {
                                        gp_Pnt probe_p(
                                            pole.X() + 2e-3 * out_v.X(),
                                            pole.Y() + 2e-3 * out_v.Y(),
                                            pole.Z() + 2e-3 * out_v.Z());
                                        solid_behind_pole =
                                            (hole_classify_pt(*solid_classifiers[solid_idx], probe_p, 1e-7) == TopAbs_IN);
                                    }
                                    if (solid_behind_pole) {
                                        sphere_caps.push_back(nbf);
                                        if ((t_pole - sphere_apex_t) * out_sign > 0.0) {
                                            sphere_apex_t = t_pole;
                                        }
                                    }
                                }
                            }
                        }
                    } else if (stype == GeomAbs_Cone) {
                        all_nbs_clean_planar_open = false;
                        gp_Cone cone = nbs.Cone();
                        double cdot = std::abs(gp_Vec(cone.Axis().Direction()).Dot(dv_grp));
                        double capex_dist = hole_point_to_line_dist(cone.Apex(), origin_grp, dir_grp);
                        if (cdot > 0.995 && capex_dist <= std::max(0.05, 0.05 * R_grp)) {
                            double t_apex = gp_Vec(origin_grp, cone.Apex()).Dot(dv_grp);
                            bool inward_taper = ((t_apex - t_end) * out_sign > 1e-3) &&
                                                std::isfinite(rh) &&
                                                (rh <= R_grp + std::max(0.05, 0.02 * R_grp));
                            if (inward_taper) {
                                double t_far = (out_sign > 0.0) ? th : tl;
                                gp_Pnt tip_pt = pt_on_axis(t_far);
                                bool solid_behind_tip = true;
                                if (solid_idx < solid_count) {
                                    gp_Pnt probe_p(
                                        tip_pt.X() + 2e-3 * out_v.X(),
                                        tip_pt.Y() + 2e-3 * out_v.Y(),
                                        tip_pt.Z() + 2e-3 * out_v.Z());
                                    solid_behind_tip =
                                        (hole_classify_pt(*solid_classifiers[solid_idx], probe_p, 1e-7) == TopAbs_IN);
                                }
                                if (solid_behind_tip) {
                                    cone_caps.push_back(nbf);
                                    if ((t_far - cone_apex_t) * out_sign > 0.0) {
                                        cone_apex_t = t_far;
                                    }
                                    // Check for optional tiny flat truncation cap at the cone tip.
                                    for (uint32_t hop2 : adj_faces[nbf]) {
                                        if (wall_set.count(hop2) > 0) continue;
                                        const TopoDS_Face& h2f = TopoDS::Face(face_map(static_cast<int>(hop2)));
                                        BRepAdaptor_Surface h2s(h2f, Standard_True);
                                        if (h2s.GetType() == GeomAbs_Plane) {
                                            gp_Dir hn = planar_face_outward_normal(h2f, h2s);
                                            if (gp_Vec(hn).Dot(in_v) > 0.995) {
                                                double hrl, hrh, htl, hth;
                                                hole_face_radial_and_axial_bounds(h2f, origin_grp, dir_grp, hrl, hrh, htl, hth);
                                                if (hrh <= R_grp + 0.05 &&
                                                    std::abs(0.5 * (htl + hth) - t_far) <= 1e-2) {
                                                    cone_caps.push_back(hop2);
                                                }
                                            }
                                        }
                                    }
                                }
                            } else {
                                // Outward chamfer/countersink at entry/exit.
                                ea.has_end_blend = true;
                            }
                        }
                    } else if (stype == GeomAbs_Torus) {
                        all_nbs_clean_planar_open = false;
                        gp_Torus tor = nbs.Torus();
                        double tdot = std::abs(gp_Vec(tor.Axis().Direction()).Dot(dv_grp));
                        double tdist = hole_point_to_line_dist(tor.Location(), origin_grp, dir_grp);
                        if (tdot > 0.995 && tdist <= std::max(0.05, 0.05 * R_grp)) {
                            double maj = tor.MajorRadius();
                            double minr = tor.MinorRadius();
                            bool is_inward_bottom_fillet =
                                (maj < R_grp + 1e-3) &&
                                (std::abs((maj + minr) - R_grp) <= std::max(0.05, 0.05 * R_grp));
                            bool is_outward_entry_fillet =
                                (maj > R_grp - 1e-3) &&
                                (std::abs((maj - minr) - R_grp) <= std::max(0.05, 0.05 * R_grp));
                            if (is_inward_bottom_fillet) {
                                inward_torus_fids.push_back(nbf);
                                // 1-hop across torus to find planar bottom floor.
                                for (uint32_t hop2 : adj_faces[nbf]) {
                                    if (wall_set.count(hop2) > 0) continue;
                                    const TopoDS_Face& h2f = TopoDS::Face(face_map(static_cast<int>(hop2)));
                                    BRepAdaptor_Surface h2s(h2f, Standard_True);
                                    if (h2s.GetType() == GeomAbs_Plane) {
                                        gp_Dir hn = planar_face_outward_normal(h2f, h2s);
                                        if (gp_Vec(hn).Dot(in_v) > 0.995) {
                                            double hrl, hrh, htl, hth;
                                            hole_face_radial_and_axial_bounds(h2f, origin_grp, dir_grp, hrl, hrh, htl, hth);
                                            double ft = gp_Vec(origin_grp, h2s.Plane().Location()).Dot(dv_grp);
                                            if (hrh <= R_grp + 0.05 && (ft - t_end) * out_sign > 1e-3) {
                                                bool solid_behind_floor = true;
                                                if (solid_idx < solid_count) {
                                                    gp_Pnt fp = pt_on_axis(ft);
                                                    gp_Pnt probe_p(
                                                        fp.X() + 2e-3 * out_v.X(),
                                                        fp.Y() + 2e-3 * out_v.Y(),
                                                        fp.Z() + 2e-3 * out_v.Z());
                                                    solid_behind_floor =
                                                        (hole_classify_pt(*solid_classifiers[solid_idx], probe_p, 1e-7) == TopAbs_IN);
                                                }
                                                if (solid_behind_floor) {
                                                    if (std::find(torus_floor_fids.begin(), torus_floor_fids.end(), hop2) == torus_floor_fids.end()) {
                                                        torus_floor_fids.push_back(hop2);
                                                    }
                                                    if ((ft - torus_floor_t) * out_sign > 0.0) {
                                                        torus_floor_t = ft;
                                                    }
                                                }
                                            }
                                        }
                                    }
                                }
                            } else if (is_outward_entry_fillet) {
                                ea.has_end_blend = true;
                            }
                        }
                    } else {
                        all_nbs_clean_planar_open = false;
                    }
                } catch (const Standard_Failure&) {
                    all_nbs_clean_planar_open = false;
                }
            }

            // Collect additional split sphere/cone/torus patches connected to detected bottom faces.
            if (!sphere_caps.empty()) {
                ea.kind = EndCapKind::RoundedSphere;
                ea.t_cap = sphere_apex_t;
                ea.cap_face_ids = sphere_caps;
            } else if (!inward_torus_fids.empty() && !torus_floor_fids.empty()) {
                ea.kind = EndCapKind::FilletedFlat;
                ea.t_cap = torus_floor_t;
                ea.cap_face_ids = inward_torus_fids;
                ea.cap_face_ids.insert(ea.cap_face_ids.end(), torus_floor_fids.begin(), torus_floor_fids.end());
            } else if (!cone_caps.empty()) {
                ea.kind = EndCapKind::Conical;
                ea.t_cap = cone_apex_t;
                ea.cap_face_ids = cone_caps;
            } else if (!flat_caps.empty()) {
                ea.kind = EndCapKind::Flat;
                ea.t_cap = t_end;
                ea.cap_face_ids = flat_caps;
            } else if (solid_behind_end) {
                ea.kind = EndCapKind::UnknownClosed;
                ea.t_cap = t_end;
            } else {
                // Verify open end does not immediately hit a solid cap inside an entry blend.
                bool stays_open = air_behind_end || (solid_idx >= solid_count);
                if (stays_open) {
                    ea.kind = EndCapKind::Open;
                    ea.t_cap = t_end;
                    ea.clean_planar_open = all_nbs_clean_planar_open && !ea.has_end_blend;
                } else {
                    ea.kind = EndCapKind::UnknownClosed;
                    ea.t_cap = t_end;
                }
            }

            std::sort(ea.cap_face_ids.begin(), ea.cap_face_ids.end());
            ea.cap_face_ids.erase(std::unique(ea.cap_face_ids.begin(), ea.cap_face_ids.end()), ea.cap_face_ids.end());
            return ea;
        };

        EndAnalysis low_end = analyze_end(t_min, gp_Dir(-dv_grp), low_adj_fids);
        EndAnalysis high_end = analyze_end(t_max, dir_grp, high_adj_fids);

        const bool has_stepped =
            has_direct_stepped_cyl || low_end.has_stepped_coaxial || high_end.has_stepped_coaxial;

        // 4. Determine exact HoleClassification, orientation, depth, remaining wall, and editability!
        uint8_t cls_code = 5; // Uncertain
        bool editable = false;
        std::string blocked_reason;
        gp_Pnt entry_pt = pt_on_axis(t_min);
        gp_Pnt bottom_pt = pt_on_axis(t_max);
        gp_Dir out_axis_dir = dir_grp;
        double total_depth = cyl_depth;
        std::vector<uint32_t> bottom_fids;
        bool has_rem_wall = false;
        double rem_wall_mm = 0.0;

        const bool low_open = (low_end.kind == EndCapKind::Open);
        const bool high_open = (high_end.kind == EndCapKind::Open);

        // Compute provisional geometry/orientation even for Uncertain so callers see accurate f64 metrics.
        if (low_open && !high_open) {
            entry_pt = pt_on_axis(t_min);
            bottom_pt = pt_on_axis(high_end.t_cap);
            out_axis_dir = dir_grp;
            total_depth = std::abs(high_end.t_cap - t_min);
            bottom_fids = high_end.cap_face_ids;
        } else if (!low_open && high_open) {
            entry_pt = pt_on_axis(t_max);
            bottom_pt = pt_on_axis(low_end.t_cap);
            out_axis_dir = gp_Dir(-dv_grp);
            total_depth = std::abs(t_max - low_end.t_cap);
            bottom_fids = low_end.cap_face_ids;
        } else {
            entry_pt = pt_on_axis(t_min);
            bottom_pt = pt_on_axis(t_max);
            out_axis_dir = dir_grp;
            total_depth = cyl_depth;
            bottom_fids = low_end.cap_face_ids;
            bottom_fids.insert(bottom_fids.end(), high_end.cap_face_ids.begin(), high_end.cap_face_ids.end());
            std::sort(bottom_fids.begin(), bottom_fids.end());
            bottom_fids.erase(std::unique(bottom_fids.begin(), bottom_fids.end()), bottom_fids.end());
        }

        // Measure remaining material wall behind any single closed blind bottom.
        if ((low_open != high_open) && solid_idx < solid_count) {
            std::set<uint32_t> excl(wall_fids.begin(), wall_fids.end());
            excl.insert(bottom_fids.begin(), bottom_fids.end());
            has_rem_wall = hole_measure_remaining_wall(
                TopoDS::Solid(solid_map(static_cast<int>(solid_idx) + 1)),
                face_map,
                excl,
                *solid_classifiers[solid_idx],
                bottom_pt,
                out_axis_dir,
                solid_bbox_diag[solid_idx],
                rem_wall_mm);
        }

        // Check structural & geometric ambiguity conditions (fail-closed -> Uncertain!).
        if (solid_count != 1 || solid_idx >= solid_count) {
            cls_code = 5;
            editable = false;
            blocked_reason =
                "Mehrkoerper-Bauteil (solid_count=" + std::to_string(solid_count) +
                ") oder offene Schale — eindeutige Bohrungszuordnung blockiert";
        } else if (!brep_valid || open_shell_count > 0 || group_non_manifold) {
            cls_code = 5;
            editable = false;
            blocked_reason =
                "Ungueltige, offene oder nicht-mannigfaltige B-Rep-Topologie erkannt";
        } else if (coverage_deg < 355.0) {
            cls_code = 5;
            editable = false;
            std::ostringstream oss;
            oss << std::fixed << std::setprecision(1)
                << "Teilzylinder oder unterbrochene Wand (" << coverage_deg
                << "° < 355° volle Umfangsabdeckung)";
            blocked_reason = oss.str();
        } else if (has_stepped) {
            cls_code = 5;
            editable = false;
            blocked_reason =
                "Gestufte oder achsversetzte koaxiale Bohrung (Stufenbohrung/Senkung/Versatz)";
        } else if (has_cross_hole_intersection) {
            cls_code = 5;
            editable = false;
            blocked_reason =
                "Quergebohrte oder seitlich verschnittene Bohrungswand";
        } else if (low_open && high_open) {
            cls_code = 0; // Through
            if (low_end.clean_planar_open && high_end.clean_planar_open) {
                editable = true;
            } else if (low_end.has_end_blend || high_end.has_end_blend) {
                editable = false;
                blocked_reason =
                    "Durchgangsbohrung besitzt Kantenverrundung oder Fase am Eintritt/Austritt";
            } else {
                editable = false;
                blocked_reason =
                    "Durchgangsbohrung endet an gekruemmter oder schraeger Flaeche";
            }
        } else if (!low_open && !high_open) {
            cls_code = 5;
            editable = false;
            blocked_reason = "Beidseitig geschlossene innere Kavitaet";
        } else {
            // Exactly 1 end open, 1 end closed!
            const EndAnalysis& closed_end = low_open ? high_end : low_end;
            const EndAnalysis& open_end = low_open ? low_end : high_end;
            switch (closed_end.kind) {
                case EndCapKind::Flat:
                    cls_code = 1; // BlindFlat
                    if (open_end.clean_planar_open && bottom_fids.size() == 1) {
                        editable = true;
                    } else if (open_end.has_end_blend) {
                        editable = false;
                        blocked_reason =
                            "Sackloch besitzt Kantenverrundung oder Fase am Eintritt";
                    } else {
                        editable = false;
                        blocked_reason =
                            "Sackloch-Eintritt oder Bodenflaeche nicht eindeutig planar orthogonal";
                    }
                    break;
                case EndCapKind::Conical:
                    cls_code = 2; // BlindConical
                    editable = false;
                    blocked_reason =
                        "Konischer Bohrerspitzen-Boden wird derzeit nicht direkt bearbeitet (E_UNSUPPORTED)";
                    break;
                case EndCapKind::RoundedSphere:
                    cls_code = 3; // BlindRoundedSphere
                    editable = false;
                    blocked_reason =
                        "Kugeliger Rundboden (GeomAbs_Sphere) wird derzeit nicht direkt bearbeitet (E_UNSUPPORTED)";
                    break;
                case EndCapKind::FilletedFlat:
                    cls_code = 4; // BlindFilletedFlat
                    editable = false;
                    blocked_reason =
                        "Bodenverrundetes Sackloch (GeomAbs_Torus + Boden) wird derzeit nicht direkt bearbeitet (E_UNSUPPORTED)";
                    break;
                default:
                    cls_code = 5; // Uncertain
                    editable = false;
                    blocked_reason =
                        "Unbekannte oder nicht-analytische Bohrungsbodenform";
                    break;
            }
        }

        std::vector<uint32_t> all_fids = wall_fids;
        all_fids.insert(all_fids.end(), bottom_fids.begin(), bottom_fids.end());
        std::sort(all_fids.begin(), all_fids.end());
        all_fids.erase(std::unique(all_fids.begin(), all_fids.end()), all_fids.end());

        gp_Pnt axis_mid_out(
            0.5 * (entry_pt.X() + bottom_pt.X()),
            0.5 * (entry_pt.Y() + bottom_pt.Y()),
            0.5 * (entry_pt.Z() + bottom_pt.Z()));

        BrepHoleFfi out{};
        out.classification = cls_code;
        for (uint32_t f : wall_fids) out.wall_face_ids.push_back(f);
        for (uint32_t f : bottom_fids) out.bottom_face_ids.push_back(f);
        for (uint32_t f : all_fids) out.all_face_ids.push_back(f);
        out.radius_mm = R_grp;
        out.diameter_mm = 2.0 * R_grp;
        out.depth_mm = total_depth;
        out.cyl_depth_mm = cyl_depth;
        out.axis_origin_x = axis_mid_out.X();
        out.axis_origin_y = axis_mid_out.Y();
        out.axis_origin_z = axis_mid_out.Z();
        out.axis_dir_x = out_axis_dir.X();
        out.axis_dir_y = out_axis_dir.Y();
        out.axis_dir_z = out_axis_dir.Z();
        out.entry_x = entry_pt.X();
        out.entry_y = entry_pt.Y();
        out.entry_z = entry_pt.Z();
        out.bottom_x = bottom_pt.X();
        out.bottom_y = bottom_pt.Y();
        out.bottom_z = bottom_pt.Z();
        out.coverage_deg = coverage_deg;
        out.solid_index = solid_idx;
        out.solid_count = solid_count;
        out.has_remaining_wall = has_rem_wall;
        out.remaining_wall_mm = rem_wall_mm;
        out.editable = editable;
        out.edit_blocked_reason = rust::String::lossy(blocked_reason);
        results.push_back(std::move(out));
    }

    return results;
}

rust::Vec<BrepHoleFfi> analyze_brep_holes_f64(const ShapeHandle& shape) {
    try {
        if (occt_is_cancelled()) {
            return rust::Vec<BrepHoleFfi>();
        }
        OcctScopedLock lock(g_occt_kernel_mutex, "AnalyzeBrepHolesF64");
        if (occt_is_cancelled() || shape.shape.IsNull()) {
            return rust::Vec<BrepHoleFfi>();
        }
        return analyze_brep_holes_f64_unlocked(shape.shape);
    } catch (...) {
        return rust::Vec<BrepHoleFfi>();
    }
}

static double compute_shape_volume_accurate_f64(const TopoDS_Shape& s) {
    Bnd_Box v_bbox;
    BRepBndLib::AddOptimal(s, v_bbox, Standard_False, Standard_False);
    if (v_bbox.IsVoid()) {
        BRepBndLib::Add(s, v_bbox);
    }
    gp_Pnt ref_pt(0.0, 0.0, 0.0);
    if (!v_bbox.IsVoid()) {
        double bx0 = 0.0, by0 = 0.0, bz0 = 0.0, bx1 = 0.0, by1 = 0.0, bz1 = 0.0;
        v_bbox.Get(bx0, by0, bz0, bx1, by1, bz1);
        double cx = 0.5 * (bx0 + bx1);
        double cy = 0.5 * (by0 + by1);
        double cz = 0.5 * (bz0 + bz1);
        if (std::isfinite(cx) && std::isfinite(cy) && std::isfinite(cz)) {
            ref_pt = gp_Pnt(cx, cy, cz);
        }
    }
    GProp_GProps vprops;
    compute_volume_props_accurate(s, vprops, ref_pt, false, false);
    return std::isfinite(vprops.Mass()) ? std::abs(vprops.Mass()) : 0.0;
}

static void compose_two_step_face_history(
    uint32_t orig_face_count,
    const ShapeHandle& step1,
    const ShapeHandle& step2,
    ShapeHandle& out) {
    std::map<uint32_t, std::vector<uint32_t>> mid_to_orig;
    for (const auto& h : step1.face_history) {
        if (h.role == 7 && h.source_id >= 1 && h.source_id <= orig_face_count) {
            auto& v = mid_to_orig[h.out_face_id];
            if (std::find(v.begin(), v.end(), h.source_id) == v.end()) {
                v.push_back(h.source_id);
            }
        }
    }
    std::vector<FaceHistoryRecordCpp> composed;
    std::map<uint32_t, uint32_t> split_counters;
    std::set<uint32_t> survived_orig;
    for (const auto& h : step2.face_history) {
        if (h.role == 7) {
            auto it = mid_to_orig.find(h.source_id);
            if (it != mid_to_orig.end() && !it->second.empty()) {
                for (uint32_t orig_id : it->second) {
                    uint32_t sp = split_counters[orig_id]++;
                    composed.push_back({h.out_face_id, 7, orig_id, sp});
                    survived_orig.insert(orig_id);
                }
                continue;
            }
        }
        composed.push_back({h.out_face_id, 8, h.source_id, h.split_index});
    }
    std::vector<uint32_t> deleted_a;
    for (uint32_t fid = 1; fid <= orig_face_count; ++fid) {
        if (survived_orig.count(fid) == 0) {
            deleted_a.push_back(fid);
        }
    }
    out.face_history = std::move(composed);
    out.deleted_a_faces = std::move(deleted_a);
    out.deleted_b_faces.clear();
}

static void remap_edited_hole_face_history(
    ShapeHandle& res,
    const std::vector<uint32_t>& orig_wall_ids,
    const std::vector<uint32_t>& orig_bottom_ids,
    const BrepHoleFfi& post_hole) {
    if (orig_wall_ids.empty()) {
        return;
    }
    std::set<uint32_t> post_walls(post_hole.wall_face_ids.begin(), post_hole.wall_face_ids.end());
    std::set<uint32_t> post_bottoms(post_hole.bottom_face_ids.begin(), post_hole.bottom_face_ids.end());

    const uint32_t anchor_wall = orig_wall_ids[0];
    uint32_t wall_split = 0;
    for (const auto& h : res.face_history) {
        if (h.role == 7 && h.source_id == anchor_wall) {
            wall_split = std::max(wall_split, h.split_index + 1);
        }
    }
    bool remapped_wall = false;
    for (auto& h : res.face_history) {
        if (h.role != 7 && post_walls.count(h.out_face_id) > 0) {
            h.role = 7;
            h.source_id = anchor_wall;
            h.split_index = wall_split++;
            remapped_wall = true;
        }
    }
    if (remapped_wall) {
        res.deleted_a_faces.erase(
            std::remove(res.deleted_a_faces.begin(), res.deleted_a_faces.end(), anchor_wall),
            res.deleted_a_faces.end());
    }

    if (!orig_bottom_ids.empty() && !post_bottoms.empty()) {
        const uint32_t anchor_bot = orig_bottom_ids[0];
        uint32_t bot_split = 0;
        for (const auto& h : res.face_history) {
            if (h.role == 7 && h.source_id == anchor_bot) {
                bot_split = std::max(bot_split, h.split_index + 1);
            }
        }
        bool remapped_bot = false;
        for (auto& h : res.face_history) {
            if (h.role != 7 && post_bottoms.count(h.out_face_id) > 0) {
                h.role = 7;
                h.source_id = anchor_bot;
                h.split_index = bot_split++;
                remapped_bot = true;
            }
        }
        if (remapped_bot) {
            res.deleted_a_faces.erase(
                std::remove(res.deleted_a_faces.begin(), res.deleted_a_faces.end(), anchor_bot),
                res.deleted_a_faces.end());
        }
    }
}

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
    RecognizedHoleEditFfiResult& report) {
    OcctScopedLock lock(g_occt_kernel_mutex, "EditRecognizedHole");
    if (occt_is_cancelled()) {
        throw std::runtime_error("E_CANCELLED|EditRecognizedHole abgebrochen");
    }
    if (shape.shape.IsNull()) {
        throw std::runtime_error("E_NULL_SHAPE|EditRecognizedHole: Quellgeometrie ist leer");
    }

    // 1. Validate classification & inputs fail-closed BEFORE inspecting/mutating geometry.
    if (expected_classification != 0 && expected_classification != 1) {
        throw std::runtime_error(
            "E_UNSUPPORTED|Nicht unterstuetzte Bohrungsgeometrie (E_UNSUPPORTED): "
            "Nur Durchgangsbohrungen (Through) und flache Sackloecher (BlindFlat) werden direkt bearbeitet");
    }
    if (edit_kind > 2) {
        throw std::runtime_error("E_INVALID_INPUT|Ungueltiger Bearbeitungsmodus (edit_kind)");
    }
    if (expected_classification == 0 && (edit_kind == 0 || edit_kind == 2 || has_target_depth)) {
        throw std::runtime_error(
            "E_INVALID_INPUT|Tiefenaenderung auf einer Durchgangsbohrung ist nicht zulaessig (fail-closed)");
    }
    const bool wants_dia = (edit_kind == 1 || edit_kind == 2);
    const bool wants_depth = (edit_kind == 0 || edit_kind == 2);
    if (wants_dia && (!has_target_diameter || !std::isfinite(target_diameter_mm) ||
                      target_diameter_mm <= 0.1 || target_diameter_mm > 1e5)) {
        throw std::runtime_error(
            "E_INVALID_INPUT|Zieldurchmesser muss endlich und > 0,1 mm (<= 100000 mm) sein");
    }
    if (wants_depth && (!has_target_depth || !std::isfinite(target_depth_mm) ||
                        target_depth_mm <= 0.1 || target_depth_mm > 1e5)) {
        throw std::runtime_error(
            "E_INVALID_INPUT|Zieltiefe muss endlich und > 0,1 mm (<= 100000 mm) sein");
    }
    if (!std::isfinite(exp_entry_x) || !std::isfinite(exp_entry_y) || !std::isfinite(exp_entry_z) ||
        !std::isfinite(exp_ax_x) || !std::isfinite(exp_ax_y) || !std::isfinite(exp_ax_z) ||
        !std::isfinite(exp_diameter_mm) || !std::isfinite(exp_depth_mm)) {
        throw std::runtime_error("E_INVALID_INPUT|Erwartete Bohrungs-Referenzwerte muessen endlich sein");
    }
    if (wall_face_ids.empty()) {
        throw std::runtime_error("E_INVALID_INPUT|Mindestens eine Bohrungswand-Flaechen-ID erforderlich");
    }

    std::vector<uint32_t> req_walls(wall_face_ids.begin(), wall_face_ids.end());
    std::vector<uint32_t> req_bottoms(bottom_face_ids.begin(), bottom_face_ids.end());
    for (uint32_t fid : req_walls) {
        if (fid == 0) {
            throw std::runtime_error("E_INVALID_INPUT|Ungueltige Wand-Flaechen-ID #0");
        }
    }
    for (uint32_t fid : req_bottoms) {
        if (fid == 0) {
            throw std::runtime_error("E_INVALID_INPUT|Ungueltige Boden-Flaechen-ID #0");
        }
    }
    std::sort(req_walls.begin(), req_walls.end());
    if (std::adjacent_find(req_walls.begin(), req_walls.end()) != req_walls.end()) {
        throw std::runtime_error("E_INVALID_INPUT|Doppelte Wand-Flaechen-ID in Bohrungsreferenz");
    }
    std::sort(req_bottoms.begin(), req_bottoms.end());
    if (std::adjacent_find(req_bottoms.begin(), req_bottoms.end()) != req_bottoms.end()) {
        throw std::runtime_error("E_INVALID_INPUT|Doppelte Boden-Flaechen-ID in Bohrungsreferenz");
    }
    if (expected_classification == 1 && req_bottoms.empty()) {
        throw std::runtime_error("E_INVALID_INPUT|Flaches Sackloch (BlindFlat) erfordert eine Bodenflaechen-ID");
    }
    if (expected_classification == 0 && !req_bottoms.empty()) {
        throw std::runtime_error("E_INVALID_INPUT|Durchgangsbohrung (Through) darf keine Bodenflaechen-IDs enthalten");
    }

    try {
        // 2. Pre-op whole-shape topology audit: single valid watertight solid required!
        TopTools_IndexedMapOfShape solids, shells, orig_faces;
        TopExp::MapShapes(shape.shape, TopAbs_SOLID, solids);
        TopExp::MapShapes(shape.shape, TopAbs_SHELL, shells);
        TopExp::MapShapes(shape.shape, TopAbs_FACE, orig_faces);
        const uint32_t orig_face_count = safe_map_extent(orig_faces);
        if (solids.Extent() != 1) {
            throw std::runtime_error(
                "E_INVALID_INPUT|Mehrkoerper- oder Nicht-Volumen-Bauteil (solid_count=" +
                std::to_string(solids.Extent()) + ") — direkte Bohrungsbearbeitung abgelehnt (fail-closed)");
        }
        uint32_t open_shells = 0;
        for (int i = 1; i <= shells.Extent(); ++i) {
            if (!BRep_Tool::IsClosed(shells(i))) {
                ++open_shells;
            }
        }
        if (open_shells > 0 || !BRepCheck_Analyzer(shape.shape, Standard_True).IsValid()) {
            throw std::runtime_error(
                "E_INVALID_SHAPE|Quell-B-Rep ist nicht gueltig oder nicht wasserdicht (fail-closed)");
        }
        const double vol_before = compute_shape_volume_accurate_f64(shape.shape);
        if (!std::isfinite(vol_before) || vol_before <= 1e-6) {
            throw std::runtime_error("E_ZERO_VOLUME|Quell-B-Rep besitzt kein positives Volumen");
        }

        // 3. Re-analyze live B-Rep in f64 and bind strictly to the exact target hole!
        rust::Vec<BrepHoleFfi> live_holes = analyze_brep_holes_f64_unlocked(shape.shape);
        const BrepHoleFfi* target = nullptr;
        for (const auto& h : live_holes) {
            std::vector<uint32_t> hw(h.wall_face_ids.begin(), h.wall_face_ids.end());
            std::sort(hw.begin(), hw.end());
            if (hw == req_walls) {
                target = &h;
                break;
            }
        }
        if (target == nullptr) {
            // Check if any requested wall face belongs to an unsupported/uncertain hole -> E_UNSUPPORTED!
            for (const auto& h : live_holes) {
                for (uint32_t wf : req_walls) {
                    if (std::find(h.wall_face_ids.begin(), h.wall_face_ids.end(), wf) != h.wall_face_ids.end()) {
                        if (h.classification != 0 && h.classification != 1) {
                            throw std::runtime_error(
                                "E_UNSUPPORTED|Nicht unterstuetzte Bohrungsgeometrie (E_UNSUPPORTED): " +
                                std::string(h.edit_blocked_reason.data(), h.edit_blocked_reason.size()));
                        }
                    }
                }
            }
            throw std::runtime_error(
                "E_INVALID_INPUT|Referenzierte Bohrungswand-Flaechen entsprechen keiner vollstaendigen Live-B-Rep-Bohrung (fail-closed)");
        }
        if (target->classification != 0 && target->classification != 1) {
            throw std::runtime_error(
                "E_UNSUPPORTED|Nicht unterstuetzte Bohrungsgeometrie (E_UNSUPPORTED): " +
                std::string(target->edit_blocked_reason.data(), target->edit_blocked_reason.size()));
        }
        if (!target->editable) {
            throw std::runtime_error(
                "E_UNSUPPORTED|Bohrung fuer direkte Bearbeitung gesperrt (E_UNSUPPORTED): " +
                std::string(target->edit_blocked_reason.data(), target->edit_blocked_reason.size()));
        }
        if (target->classification != expected_classification) {
            throw std::runtime_error(
                "E_INVALID_INPUT|Bohrungsklassifikation im Live-B-Rep hat sich geaendert (fail-closed)");
        }
        std::vector<uint32_t> live_bottoms(target->bottom_face_ids.begin(), target->bottom_face_ids.end());
        std::sort(live_bottoms.begin(), live_bottoms.end());
        if (live_bottoms != req_bottoms) {
            throw std::runtime_error(
                "E_INVALID_INPUT|Bodenflaechen-Referenz stimmt nicht mit Live-B-Rep ueberein (fail-closed)");
        }

        // 4. Strict geometric drift check against expected f64 entry / axis / diameter / depth.
        gp_Pnt live_entry(target->entry_x, target->entry_y, target->entry_z);
        gp_Pnt live_bottom(target->bottom_x, target->bottom_y, target->bottom_z);
        gp_Dir live_dir(target->axis_dir_x, target->axis_dir_y, target->axis_dir_z);
        gp_Pnt exp_entry(exp_entry_x, exp_entry_y, exp_entry_z);
        gp_Vec exp_ax_v(exp_ax_x, exp_ax_y, exp_ax_z);
        if (exp_ax_v.Magnitude() < 1e-9) {
            throw std::runtime_error("E_INVALID_INPUT|Erwarteter Achsvektor ist Nullvektor");
        }
        gp_Dir exp_dir(exp_ax_v);
        double dot_ax = gp_Vec(live_dir).Dot(gp_Vec(exp_dir));
        bool dir_ok = (expected_classification == 1)
            ? (dot_ax >= 1.0 - 1e-5)
            : (std::abs(dot_ax) >= 1.0 - 1e-5);
        double entry_drift = (expected_classification == 1)
            ? live_entry.Distance(exp_entry)
            : std::min(live_entry.Distance(exp_entry), live_bottom.Distance(exp_entry));
        if (!dir_ok || entry_drift > 1e-2 ||
            std::abs(target->diameter_mm - exp_diameter_mm) > 1e-2 ||
            std::abs(target->depth_mm - exp_depth_mm) > 1e-2) {
            throw std::runtime_error(
                "E_INVALID_INPUT|Geometrie-Drift erkannt: Live-B-Rep weicht von erwarteter Bohrungsachse/-durchmesser/-tiefe ab (fail-closed)");
        }

        const double r_old = target->radius_mm;
        const double d_old = target->depth_mm;
        const double r_new = wants_dia ? (0.5 * target_diameter_mm) : r_old;
        const double d_new = wants_depth ? target_depth_mm : d_old;
        const bool dia_changed = (std::abs(r_new - r_old) >= 1e-4);
        const bool depth_changed = (std::abs(d_new - d_old) >= 1e-4);
        if (!dia_changed && !depth_changed) {
            throw std::runtime_error(
                "E_INVALID_INPUT|Keine Aenderung erkannt (No-op: Zielwerte entsprechen aktueller Bohrung)");
        }

        // 5. Floating-origin local frame for large world coordinates (> 1 m from origin):
        //    Run BOTH SolidClassifier probes AND OCCT booleans centered at (0, 0, 0) so oblique
        //    3D geometry at 250 m / 750 m retains full 53-bit IEEE-754 mantissa precision!
        const bool use_floating_origin = (live_entry.XYZ().Modulus() > 1e3);
        TopoDS_Shape work_shape = shape.shape;
        gp_Pnt work_entry = live_entry;
        gp_Pnt work_bottom = live_bottom;
        std::vector<uint32_t> local_to_orig_fid;
        if (use_floating_origin) {
            gp_Trsf to_local;
            to_local.SetTranslation(live_entry, gp_Pnt(0.0, 0.0, 0.0));
            BRepBuilderAPI_Transform xf_in(shape.shape, to_local, Standard_True);
            if (xf_in.IsDone() && !xf_in.Shape().IsNull()) {
                work_shape = xf_in.Shape();
                work_entry = gp_Pnt(0.0, 0.0, 0.0);
                work_bottom = live_bottom.Transformed(to_local);
                TopTools_IndexedMapOfShape local_faces;
                TopExp::MapShapes(work_shape, TopAbs_FACE, local_faces);
                local_to_orig_fid.assign(static_cast<size_t>(local_faces.Extent()) + 1, 0);
                for (int fi = 1; fi <= orig_faces.Extent(); ++fi) {
                    try {
                        TopoDS_Shape mf = xf_in.ModifiedShape(orig_faces(fi));
                        int lidx = local_faces.FindIndex(mf);
                        if (lidx >= 1 && lidx <= local_faces.Extent()) {
                            local_to_orig_fid[static_cast<size_t>(lidx)] = static_cast<uint32_t>(fi);
                        }
                    } catch (const Standard_Failure&) {
                    }
                }
            }
        }
        const uint32_t work_face_count = use_floating_origin && !local_to_orig_fid.empty()
            ? static_cast<uint32_t>(local_to_orig_fid.size() - 1)
            : orig_face_count;

        // Strict pre-op breakthrough & collision guards via SolidClassifier in local frame!
        TopTools_IndexedMapOfShape work_solids;
        TopExp::MapShapes(work_shape, TopAbs_SOLID, work_solids);
        const TopoDS_Solid& sol =
            (work_solids.Extent() == 1) ? TopoDS::Solid(work_solids(1)) : TopoDS::Solid(solids(1));
        BRepClass3d_SolidClassifier cls(sol);
        gp_Dir x_dir, y_dir;
        hole_orthonormal_basis(live_dir, x_dir, y_dir);
        const gp_Vec ax_v(live_dir);
        const gp_Vec xv(x_dir);
        const gp_Vec yv(y_dir);

        auto cyl_pt = [&](double r, double ang, double s) -> gp_Pnt {
            double ca = std::cos(ang);
            double sa = std::sin(ang);
            return gp_Pnt(
                work_entry.X() + r * (ca * xv.X() + sa * yv.X()) + s * ax_v.X(),
                work_entry.Y() + r * (ca * xv.Y() + sa * yv.Y()) + s * ax_v.Y(),
                work_entry.Z() + r * (ca * xv.Z() + sa * yv.Z()) + s * ax_v.Z());
        };

        // Ensure existing hole interior is genuinely void (no coaxial internal pin/island).
        for (int k = 1; k <= 3; ++k) {
            double s = d_old * (static_cast<double>(k) / 4.0);
            if (hole_classify_pt(cls, cyl_pt(0.0, 0.0, s), 1e-7) != TopAbs_OUT) {
                throw std::runtime_error(
                    "E_INVALID_INPUT|Bohrungsinnenraum ist nicht frei (internes Hindernis erkannt, fail-closed)");
            }
        }

        constexpr double kMinSafetyMargin = 1e-2; // 10 um minimum intact wall/web margin!

        // 5a. Blind depth increase breakthrough check (web & full disk behind new bottom!).
        if (expected_classification == 1 && d_new > d_old + 1e-6) {
            if (!target->has_remaining_wall ||
                (d_new - d_old) >= (target->remaining_wall_mm - kMinSafetyMargin)) {
                throw std::runtime_error(
                    "E_INVALID_INPUT|Tiefenerhoehung wuerde Restwand/Materialsteg oder gegenueberliegende Bohrung durchbrechen (fail-closed)");
            }
            const double r_check = std::max(r_old, r_new);
            const double r_rings[4] = {0.0, 0.5 * r_check, std::max(0.0, r_check - 1e-3), r_check + kMinSafetyMargin};
            const int n_s = 6;
            for (int is = 0; is < n_s; ++is) {
                double s = (d_old + 2e-3) +
                           (static_cast<double>(is) / static_cast<double>(n_s - 1)) *
                               ((d_new + kMinSafetyMargin) - (d_old + 2e-3));
                for (double rr : r_rings) {
                    int n_ang = (rr < 1e-9) ? 1 : 16;
                    for (int ia = 0; ia < n_ang; ++ia) {
                        double ang = static_cast<double>(ia) * (2.0 * M_PI / n_ang);
                        if (hole_classify_pt(cls, cyl_pt(rr, ang, s), 1e-7) != TopAbs_IN) {
                            throw std::runtime_error(
                                "E_INVALID_INPUT|Tiefenerhoehung durchbricht Materialsteg, Aussenwand oder Nachbarkavitaet (fail-closed)");
                        }
                    }
                }
            }
        }

        // 5b. Diameter increase outer-wall / neighbor-cavity breakthrough check!
        if (r_new > r_old + 1e-6) {
            const double s_top = (expected_classification == 1) ? d_new : d_old;
            const double s_lo = std::min(1e-2, 0.05 * s_top);
            const double s_hi = std::max(s_lo, s_top - std::min(1e-2, 0.05 * s_top));
            const double dr = r_new - r_old;
            const double r_rings[4] = {
                r_old + std::min(2e-3, 0.25 * dr),
                r_old + 0.5 * dr,
                r_new - std::min(1e-3, 0.1 * dr),
                r_new + kMinSafetyMargin};
            constexpr int kNS = 9;
            constexpr int kNAng = 24;
            for (int is = 0; is < kNS; ++is) {
                double s = s_lo + (static_cast<double>(is) / static_cast<double>(kNS - 1)) * (s_hi - s_lo);
                for (double rr : r_rings) {
                    for (int ia = 0; ia < kNAng; ++ia) {
                        double ang = static_cast<double>(ia) * (2.0 * M_PI / kNAng);
                        if (hole_classify_pt(cls, cyl_pt(rr, ang, s), 1e-7) != TopAbs_IN) {
                            throw std::runtime_error(
                                "E_INVALID_INPUT|Durchmessererhoehung durchbricht Aussenwand oder Nachbarkavitaet (fail-closed)");
                        }
                    }
                }
            }
            // Check widened entry (and exit for Through) opens cleanly into free air (not stepping into a taller boss!).
            for (int ia = 0; ia < kNAng; ++ia) {
                double ang = static_cast<double>(ia) * (2.0 * M_PI / kNAng);
                if (hole_classify_pt(cls, cyl_pt(r_new + kMinSafetyMargin, ang, -kMinSafetyMargin), 1e-7) != TopAbs_OUT) {
                    throw std::runtime_error(
                        "E_INVALID_INPUT|Erweiterter Bohrungseintritt kollidiert mit angrenzender Stufe/Geometrie (fail-closed)");
                }
                if (expected_classification == 0) {
                    if (hole_classify_pt(cls, cyl_pt(r_new + kMinSafetyMargin, ang, d_old + kMinSafetyMargin), 1e-7) != TopAbs_OUT) {
                        throw std::runtime_error(
                            "E_INVALID_INPUT|Erweiterter Bohrungsaustritt kollidiert mit angrenzender Stufe/Geometrie (fail-closed)");
                    }
                }
            }
        }

        // Helpers for safe overlap/clearance distances into existing solid or open air.
        auto safe_radial_overlap = [&](double s_lo, double s_hi) -> double {
            const double cands[4] = {0.05, 0.02, 0.005, 0.001};
            for (double c : cands) {
                if (c > 0.1 * r_old) continue;
                bool ok = true;
                for (int is = 0; is < 3 && ok; ++is) {
                    double frac = 0.1 + 0.4 * static_cast<double>(is);
                    double s = s_lo + frac * (s_hi - s_lo);
                    for (int ia = 0; ia < 16; ++ia) {
                        double ang = static_cast<double>(ia) * (2.0 * M_PI / 16.0);
                        if (hole_classify_pt(cls, cyl_pt(r_old + 1.5 * c, ang, s), 1e-7) != TopAbs_IN) {
                            ok = false;
                            break;
                        }
                    }
                }
                if (ok) return c;
            }
            return 0.0;
        };

        auto safe_axial_overlap_behind = [&](double r_max_plug) -> double {
            if (!target->has_remaining_wall || target->remaining_wall_mm <= 4e-3) {
                return 0.0;
            }
            const double cap = 0.25 * target->remaining_wall_mm;
            const double cands[4] = {0.05, 0.02, 0.005, 0.001};
            for (double c : cands) {
                if (c > cap) continue;
                bool ok = (hole_classify_pt(cls, cyl_pt(0.0, 0.0, d_old + 1.5 * c), 1e-7) == TopAbs_IN);
                for (int ia = 0; ia < 12 && ok; ++ia) {
                    double ang = static_cast<double>(ia) * (2.0 * M_PI / 12.0);
                    if (hole_classify_pt(cls, cyl_pt(r_max_plug, ang, d_old + 1.5 * c), 1e-7) != TopAbs_IN) {
                        ok = false;
                    }
                }
                if (ok) return c;
            }
            return 0.0;
        };

        auto safe_air_margin = [&](double s_base, double sign_out, double r_chk) -> double {
            const double cands[4] = {0.5, 0.2, 0.05, 0.01};
            for (double c : cands) {
                bool ok = true;
                for (double mult : {0.5, 1.0, 1.5}) {
                    double s = s_base + sign_out * (c * mult);
                    if (hole_classify_pt(cls, cyl_pt(0.0, 0.0, s), 1e-7) != TopAbs_OUT) {
                        ok = false;
                        break;
                    }
                    for (int ia = 0; ia < 12 && ok; ++ia) {
                        double ang = static_cast<double>(ia) * (2.0 * M_PI / 12.0);
                        if (hole_classify_pt(cls, cyl_pt(r_chk, ang, s), 1e-7) != TopAbs_OUT) {
                            ok = false;
                        }
                    }
                }
                if (ok) return c;
            }
            return 1e-3;
        };

        auto make_cyl_span = [&](double rad, double s_start, double s_end) -> TopoDS_Shape {
            gp_Pnt p0(
                work_entry.X() + s_start * ax_v.X(),
                work_entry.Y() + s_start * ax_v.Y(),
                work_entry.Z() + s_start * ax_v.Z());
            double h = s_end - s_start;
            if (!std::isfinite(h) || h <= 1e-5 || !std::isfinite(rad) || rad <= 1e-5) {
                throw std::runtime_error("E_OPERATION_FAILED|Ungueltige Hilfszylinder-Abmessungen");
            }
            BRepPrimAPI_MakeCylinder mk(gp_Ax2(p0, live_dir), rad, h);
            mk.Build();
            if (!mk.IsDone() || mk.Shape().IsNull()) {
                throw std::runtime_error("E_OPERATION_FAILED|OCCT MakeCylinder fehlgeschlagen");
            }
            return mk.Shape();
        };

        // Anchors the cylinder's base cap at the exact 0-ULP bottom point `s_end` pointing back
        // along `-live_dir` so large-coordinate oblique blind cuts never suffer ULP plane drift
        // from subtracting `eps_air_entry` and adding it back.
        auto make_cyl_anchored_bottom = [&](double rad, double s_start, double s_end) -> TopoDS_Shape {
            gp_Pnt p_end = (!depth_changed && std::abs(s_end - d_old) < 1e-9)
                ? work_bottom
                : gp_Pnt(
                      work_entry.X() + s_end * ax_v.X(),
                      work_entry.Y() + s_end * ax_v.Y(),
                      work_entry.Z() + s_end * ax_v.Z());
            double h = s_end - s_start;
            if (!std::isfinite(h) || h <= 1e-5 || !std::isfinite(rad) || rad <= 1e-5) {
                throw std::runtime_error("E_OPERATION_FAILED|Ungueltige Hilfszylinder-Abmessungen");
            }
            BRepPrimAPI_MakeCylinder mk(gp_Ax2(p_end, gp_Dir(-ax_v)), rad, h);
            mk.Build();
            if (!mk.IsDone() || mk.Shape().IsNull()) {
                throw std::runtime_error("E_OPERATION_FAILED|OCCT MakeCylinder fehlgeschlagen");
            }
            return mk.Shape();
        };

        // 6. Execute exact local B-Rep operation for each proven case!
        std::unique_ptr<ShapeHandle> result;
        const double eps_air_entry = safe_air_margin(0.0, -1.0, std::max(r_old, r_new));

        if (expected_classification == 0) {
            // THROUGH HOLE (1-face OR multi-face split cylinder!): diameter edit only.
            const double eps_air_exit = safe_air_margin(d_old, +1.0, std::max(r_old, r_new));
            if (r_new > r_old) {
                // Enlarge through-bore: single clean cut swallowing all split wall faces.
                TopoDS_Shape cutter = make_cyl_span(r_new, -eps_air_entry, d_old + eps_air_exit);
                result = run_boolean_with_healing<BRepAlgoAPI_Cut>(work_shape, cutter, "EditThroughHoleEnlarge");
            } else {
                // Shrink through-bore: fuse annular sleeve flush with entry & exit planes [0, d_old].
                double eps_r = safe_radial_overlap(0.0, d_old);
                TopoDS_Shape sleeve = build_axial_annular_solid(
                    work_entry, live_dir, x_dir, y_dir,
                    r_new, r_old + eps_r, 0.0, d_old, 0.0, 2.0 * M_PI);
                auto fused = run_boolean_with_healing<BRepAlgoAPI_Fuse>(work_shape, sleeve, "EditThroughHoleShrink");
                // Guarded unify to merge flush annular rings back into entry/exit planes seamlessly.
                Handle(BRepTools_History) u_hist;
                TopoDS_Shape unified = unify_same_domain_guarded(fused->shape, -1.0, &u_hist);
                if (!unified.IsSame(fused->shape) && BRepCheck_Analyzer(unified, Standard_True).IsValid()) {
                    Handle(BRepTools_History) f_hist;
                    auto u_res = finalize_solid(unified, "EditThroughHoleShrinkUnify", &f_hist);
                    Handle(BRepTools_History) comb = new BRepTools_History();
                    if (!u_hist.IsNull()) comb->Merge(u_hist);
                    if (!f_hist.IsNull()) comb->Merge(f_hist);
                    attach_brep_tools_history(*u_res, fused->shape, TopoDS_Shape(), comb);
                    compose_two_step_face_history(work_face_count, *fused, *u_res, *u_res);
                    result = std::move(u_res);
                } else {
                    result = std::move(fused);
                }
            }
        } else {
            // Helper: full-height flush plug [0, d_old + eps_z] + clean re-drill [-eps_air, d_new]
            // + guarded entry-plane unify. Avoids mid-cylinder oblique-STEP fuse cell splits!
            auto plug_flush_and_redrill = [&](double target_r, double target_d, bool cap_eps_to_dr)
                -> std::unique_ptr<ShapeHandle> {
                double eps_r = safe_radial_overlap(0.0, d_old);
                if (cap_eps_to_dr && target_r > r_old + 2e-3) {
                    eps_r = std::min(eps_r, 0.5 * (target_r - r_old));
                }
                double eps_z = safe_axial_overlap_behind(r_old + eps_r);
                TopoDS_Shape plug = make_cyl_span(r_old + eps_r, 0.0, d_old + eps_z);
                auto step1 = run_boolean_with_healing<BRepAlgoAPI_Fuse>(
                    work_shape, plug, "EditBlindHoleFlushPlug");
                TopoDS_Shape cutter = make_cyl_anchored_bottom(target_r, -eps_air_entry, target_d);
                auto step2 = run_boolean_with_healing<BRepAlgoAPI_Cut>(
                    step1->shape, cutter, "EditBlindHoleFlushRedrill");
                compose_two_step_face_history(work_face_count, *step1, *step2, *step2);
                Handle(BRepTools_History) u_hist;
                TopoDS_Shape unified = unify_same_domain_guarded(step2->shape, -1.0, &u_hist);
                if (!unified.IsSame(step2->shape) && BRepCheck_Analyzer(unified, Standard_True).IsValid()) {
                    Handle(BRepTools_History) f_hist;
                    auto u_res = finalize_solid(unified, "EditBlindHoleFlushUnify", &f_hist);
                    Handle(BRepTools_History) comb = new BRepTools_History();
                    if (!u_hist.IsNull()) comb->Merge(u_hist);
                    if (!f_hist.IsNull()) comb->Merge(f_hist);
                    attach_brep_tools_history(*u_res, step2->shape, TopoDS_Shape(), comb);
                    compose_two_step_face_history(work_face_count, *step2, *u_res, *u_res);
                    return u_res;
                }
                return step2;
            };

            // BLIND FLAT HOLE: independent depth (shallower/deeper) and/or diameter (larger/smaller).
            if (!dia_changed && d_new < d_old) {
                // Case 1: Shallower blind hole, same diameter -> try fast 1-step local bottom plug
                // [d_new, d_old + eps_z], falling back to flush-plug + re-drill if OCCT splits an
                // oblique large-coordinate STEP cylinder into >1 solids.
                double eps_r = safe_radial_overlap(d_new, d_old);
                double eps_z = safe_axial_overlap_behind(r_old + eps_r);
                TopoDS_Shape plug = make_cyl_span(r_old + eps_r, d_new, d_old + eps_z);
                auto fast_res = run_boolean_with_healing<BRepAlgoAPI_Fuse>(
                    work_shape, plug, "EditBlindHoleShallower");
                TopTools_IndexedMapOfShape fsol;
                TopExp::MapShapes(fast_res->shape, TopAbs_SOLID, fsol);
                if (fsol.Extent() == 1 && BRepCheck_Analyzer(fast_res->shape, Standard_True).IsValid()) {
                    result = std::move(fast_res);
                } else {
                    result = plug_flush_and_redrill(r_old, d_new, false);
                }
            } else if (!dia_changed && d_new > d_old) {
                // Case 2: Deeper blind hole, same diameter -> cut extension from inside void to d_new, then unify wall.
                double eps_start = std::min(0.5, 0.25 * d_old);
                TopoDS_Shape cutter = make_cyl_anchored_bottom(r_old, std::max(0.0, d_old - eps_start), d_new);
                auto cut_res = run_boolean_with_healing<BRepAlgoAPI_Cut>(work_shape, cutter, "EditBlindHoleDeeper");
                Handle(BRepTools_History) u_hist;
                TopoDS_Shape unified = unify_same_domain_guarded(cut_res->shape, -1.0, &u_hist);
                if (!unified.IsSame(cut_res->shape) && BRepCheck_Analyzer(unified, Standard_True).IsValid()) {
                    Handle(BRepTools_History) f_hist;
                    auto u_res = finalize_solid(unified, "EditBlindHoleDeeperUnify", &f_hist);
                    Handle(BRepTools_History) comb = new BRepTools_History();
                    if (!u_hist.IsNull()) comb->Merge(u_hist);
                    if (!f_hist.IsNull()) comb->Merge(f_hist);
                    attach_brep_tools_history(*u_res, cut_res->shape, TopoDS_Shape(), comb);
                    compose_two_step_face_history(work_face_count, *cut_res, *u_res, *u_res);
                    result = std::move(u_res);
                } else {
                    result = std::move(cut_res);
                }
            } else if (r_new > r_old && d_new >= d_old - 1e-6) {
                // Case 3a: Enlarge diameter (same or deeper) -> single clean cut [-eps_air_entry, d_new].
                TopoDS_Shape cutter = make_cyl_anchored_bottom(r_new, -eps_air_entry, d_new);
                result = run_boolean_with_healing<BRepAlgoAPI_Cut>(work_shape, cutter, "EditBlindHoleEnlarge");
            } else if (r_new > r_old && d_new < d_old) {
                // Case 3b: Enlarge diameter AND shallower -> flush plug [0, d_old + eps_z] with
                // eps_r <= 0.5*(r_new - r_old) so re-drill swallows the entire plug cleanly!
                result = plug_flush_and_redrill(r_new, d_new, true);
            } else {
                // Case 3c: Shrink diameter (any depth) -> flush plug [0, d_old+eps_z] + re-drill + unify entry.
                result = plug_flush_and_redrill(r_new, d_new, false);
            }
        }

        // Transform back from local floating-origin frame to exact world coordinates, mapping
        // local face_history IDs back to original input & world output 1-based face indices!
        if (use_floating_origin && !local_to_orig_fid.empty() && result && !result->shape.IsNull()) {
            gp_Trsf to_world;
            to_world.SetTranslation(gp_Pnt(0.0, 0.0, 0.0), live_entry);
            BRepBuilderAPI_Transform xf_out(result->shape, to_world, Standard_True);
            if (!xf_out.IsDone() || xf_out.Shape().IsNull()) {
                throw std::runtime_error("E_OPERATION_FAILED|Floating-Origin Ruecktransformation fehlgeschlagen");
            }
            TopTools_IndexedMapOfShape local_out_faces, world_out_faces;
            TopExp::MapShapes(result->shape, TopAbs_FACE, local_out_faces);
            TopExp::MapShapes(xf_out.Shape(), TopAbs_FACE, world_out_faces);
            std::vector<uint32_t> local_out_to_world(static_cast<size_t>(local_out_faces.Extent()) + 1, 0);
            for (int fi = 1; fi <= local_out_faces.Extent(); ++fi) {
                try {
                    TopoDS_Shape mf = xf_out.ModifiedShape(local_out_faces(fi));
                    int widx = world_out_faces.FindIndex(mf);
                    if (widx >= 1 && widx <= world_out_faces.Extent()) {
                        local_out_to_world[static_cast<size_t>(fi)] = static_cast<uint32_t>(widx);
                    }
                } catch (const Standard_Failure&) {
                }
            }
            auto world_handle = std::make_unique<ShapeHandle>(xf_out.Shape());
            std::set<uint32_t> survived_orig;
            for (const auto& h : result->face_history) {
                if (h.out_face_id < 1 || h.out_face_id >= local_out_to_world.size()) continue;
                uint32_t w_out = local_out_to_world[h.out_face_id];
                if (w_out == 0) continue;
                if (h.role == 7 && h.source_id >= 1 && h.source_id < local_to_orig_fid.size()) {
                    uint32_t o_src = local_to_orig_fid[h.source_id];
                    if (o_src != 0) {
                        world_handle->face_history.push_back({w_out, 7, o_src, h.split_index});
                        survived_orig.insert(o_src);
                        continue;
                    }
                }
                world_handle->face_history.push_back({w_out, h.role, h.source_id, h.split_index});
            }
            for (uint32_t fid = 1; fid <= orig_face_count; ++fid) {
                if (survived_orig.count(fid) == 0) {
                    world_handle->deleted_a_faces.push_back(fid);
                }
            }
            result = std::move(world_handle);
        }

        // 7. Strict post-op verification BEFORE returning (fail-closed!):
        //    BRepCheck_Analyzer::IsValid(), solid_count == 1, open_shell_count == 0,
        //    AND exact analytical DeltaV check!
        if (!result || result->shape.IsNull()) {
            throw std::runtime_error("E_OPERATION_FAILED|Post-Op-Pruefung fehlgeschlagen: leeres Ergebnis");
        }
        TopTools_IndexedMapOfShape post_solids, post_shells;
        TopExp::MapShapes(result->shape, TopAbs_SOLID, post_solids);
        TopExp::MapShapes(result->shape, TopAbs_SHELL, post_shells);
        uint32_t post_open = 0;
        for (int i = 1; i <= post_shells.Extent(); ++i) {
            if (!BRep_Tool::IsClosed(post_shells(i))) {
                ++post_open;
            }
        }
        const bool post_brep_ok = (BRepCheck_Analyzer(result->shape, Standard_True).IsValid() == Standard_True);
        if (post_solids.Extent() != 1 || post_open != 0 || !post_brep_ok) {
            std::ostringstream oss;
            oss << "E_INVALID_SHAPE|Post-Op-Pruefung fehlgeschlagen: BRepCheck="
                << (post_brep_ok ? "ok" : "ungueltig")
                << ", solid_count=" << post_solids.Extent()
                << ", open_shells=" << post_open << " [vols=";
            for (int si = 1; si <= post_solids.Extent(); ++si) {
                if (si > 1) oss << ",";
                oss << compute_shape_volume_accurate_f64(post_solids(si));
            }
            oss << "] (fail-closed)";
            throw std::runtime_error(oss.str());
        }

        const double vol_after = compute_shape_volume_accurate_f64(result->shape);
        const double actual_dv = vol_after - vol_before;
        const double expected_dv = (expected_classification == 0)
            ? (M_PI * (r_old * r_old - r_new * r_new) * d_old)
            : (M_PI * (r_old * r_old * d_old - r_new * r_new * d_new));
        const double dv_tol = std::max(1e-2, 1e-3 * std::abs(expected_dv));
        if (!std::isfinite(vol_after) || !std::isfinite(actual_dv) ||
            std::abs(actual_dv - expected_dv) > dv_tol) {
            std::ostringstream oss;
            oss << std::fixed << std::setprecision(4)
                << "E_OPERATION_FAILED|Post-Op-Volumenpruefung fehlgeschlagen (fail-closed): "
                << "Ist-DeltaV=" << actual_dv << " mm3, Soll-DeltaV=" << expected_dv
                << " mm3 (Toleranz " << dv_tol << " mm3)";
            throw std::runtime_error(oss.str());
        }

        // Verify the edited hole re-recognizes cleanly with exact target geometry and remap TNP history!
        rust::Vec<BrepHoleFfi> post_holes = analyze_brep_holes_f64_unlocked(result->shape);
        const BrepHoleFfi* matched_post = nullptr;
        for (const auto& ph : post_holes) {
            if (ph.classification != expected_classification) continue;
            gp_Pnt pe(ph.entry_x, ph.entry_y, ph.entry_z);
            gp_Pnt pb(ph.bottom_x, ph.bottom_y, ph.bottom_z);
            gp_Dir pd(ph.axis_dir_x, ph.axis_dir_y, ph.axis_dir_z);
            double ddot = gp_Vec(pd).Dot(ax_v);
            bool dir_m = (expected_classification == 1)
                ? (ddot >= 1.0 - 1e-4)
                : (std::abs(ddot) >= 1.0 - 1e-4);
            double e_dist = (expected_classification == 1)
                ? pe.Distance(live_entry)
                : std::min(pe.Distance(live_entry), pb.Distance(live_entry));
            if (dir_m && e_dist <= 2e-2 &&
                std::abs(ph.diameter_mm - 2.0 * r_new) <= 2e-2 &&
                std::abs(ph.depth_mm - d_new) <= 2e-2) {
                matched_post = &ph;
                break;
            }
        }
        if (matched_post == nullptr) {
            throw std::runtime_error(
                "E_OPERATION_FAILED|Post-Op-Verifikation fehlgeschlagen: bearbeitete Bohrung konnte nicht mit Zielmassen bestaetigt werden (fail-closed)");
        }
        remap_edited_hole_face_history(*result, req_walls, req_bottoms, *matched_post);

        report.volume_before_mm3 = vol_before;
        report.volume_after_mm3 = vol_after;
        report.actual_delta_volume_mm3 = actual_dv;
        report.expected_delta_volume_mm3 = expected_dv;
        report.old_diameter_mm = 2.0 * r_old;
        report.new_diameter_mm = 2.0 * r_new;
        report.old_depth_mm = d_old;
        report.new_depth_mm = d_new;
        return result;
    } catch (const OcctCancelledError&) {
        throw std::runtime_error("E_CANCELLED|EditRecognizedHole abgebrochen");
    } catch (const Standard_Failure& ex) {
        throw std::runtime_error(std::string("E_OPERATION_FAILED|OCCT EditRecognizedHole Fehler: ") + occt_err_msg(ex));
    } catch (const std::exception&) {
        throw;
    } catch (...) {
        throw std::runtime_error("E_OPERATION_FAILED|Unbekannte C++-Ausnahme in edit_recognized_hole_shape");
    }
}

} // namespace hainbuch

extern "C" {

struct StepImportClassificationC {
    uint32_t classification_code;
    uint32_t solid_count;
    uint32_t primary_shell_count;
    uint32_t primary_open_shell_count;
    uint32_t primary_face_count;
    uint32_t supplemental_shell_count;
    uint32_t supplemental_open_shell_count;
    uint32_t supplemental_closed_shell_count;
    uint32_t supplemental_face_count;
    uint32_t wireframe_edge_count;
    uint32_t advanced_brep_rep_count;
    uint32_t manifold_surface_rep_count;
    uint32_t geom_bounded_surface_rep_count;
    uint32_t shell_based_surface_model_count;
    double primary_solid_area_mm2;
    double supplemental_area_mm2;
    double raw_compound_volume_mm3;
    double raw_compound_area_mm2;
    uint8_t has_supplemental_bbox;
    double supplemental_bbox_min_mm[3];
    double supplemental_bbox_max_mm[3];
    char* supplemental_names_lines;
    char* ambiguity_reasons_lines;
};

struct PmiDatumExtC {
    const char* letter;
    uint32_t face_id;
};

struct PmiGdtExtC {
    uint32_t gdt_type;
    double tolerance_mm;
    uint32_t face_id;
    const uint32_t* extra_face_ids;
    size_t extra_face_count;
    const char* datum_letter;
    const char* note;
    uint32_t modifier_bits;
};

struct PmiDimExtC {
    uint32_t dim_kind;
    const char* name;
    const uint32_t* first_face_ids;
    size_t first_face_count;
    const uint32_t* second_face_ids;
    size_t second_face_count;
    uint8_t has_nominal;
    double nominal_si;
    uint8_t has_plus_minus;
    double lower_tol_si;
    double upper_tol_si;
    uint8_t has_range;
    double lower_limit_si;
    double upper_limit_si;
};

hainbuch::ShapeHandle* hainbuch_import_step_classified_with_supplemental(
    const char* path_utf8,
    StepImportClassificationC* cls_out,
    hainbuch::ShapeHandle** supplemental_out,
    char** err_out) {
    if (err_out != nullptr) {
        *err_out = nullptr;
    }
    if (supplemental_out != nullptr) {
        *supplemental_out = nullptr;
    }
    if (cls_out != nullptr) {
        std::memset(cls_out, 0, sizeof(StepImportClassificationC));
    }
    if (path_utf8 == nullptr || path_utf8[0] == '\0') {
        if (err_out != nullptr) {
            *err_out = hainbuch::dup_c_string("E_INVALID_INPUT|STEP path cannot be empty");
        }
        return nullptr;
    }
    try {
        hainbuch::StepImportClassificationCpp cls;
        std::unique_ptr<hainbuch::ShapeHandle> supp_handle;
        std::unique_ptr<hainbuch::ShapeHandle> handle =
            hainbuch::import_step_classified_impl(
                std::string(path_utf8),
                cls,
                (supplemental_out != nullptr) ? &supp_handle : nullptr);
        if (cls_out != nullptr) {
            cls_out->classification_code = cls.classification_code;
            cls_out->solid_count = cls.solid_count;
            cls_out->primary_shell_count = cls.primary_shell_count;
            cls_out->primary_open_shell_count = cls.primary_open_shell_count;
            cls_out->primary_face_count = cls.primary_face_count;
            cls_out->supplemental_shell_count = cls.supplemental_shell_count;
            cls_out->supplemental_open_shell_count = cls.supplemental_open_shell_count;
            cls_out->supplemental_closed_shell_count = cls.supplemental_closed_shell_count;
            cls_out->supplemental_face_count = cls.supplemental_face_count;
            cls_out->wireframe_edge_count = cls.wireframe_edge_count;
            cls_out->advanced_brep_rep_count = cls.advanced_brep_rep_count;
            cls_out->manifold_surface_rep_count = cls.manifold_surface_rep_count;
            cls_out->geom_bounded_surface_rep_count = cls.geom_bounded_surface_rep_count;
            cls_out->shell_based_surface_model_count = cls.shell_based_surface_model_count;
            cls_out->primary_solid_area_mm2 = cls.primary_solid_area_mm2;
            cls_out->supplemental_area_mm2 = cls.supplemental_area_mm2;
            cls_out->raw_compound_volume_mm3 = cls.raw_compound_volume_mm3;
            cls_out->raw_compound_area_mm2 = cls.raw_compound_area_mm2;
            cls_out->has_supplemental_bbox = cls.has_supplemental_bbox ? 1u : 0u;
            for (int k = 0; k < 3; ++k) {
                cls_out->supplemental_bbox_min_mm[k] = cls.supplemental_bbox_min_mm[k];
                cls_out->supplemental_bbox_max_mm[k] = cls.supplemental_bbox_max_mm[k];
            }

            std::string names_joined;
            for (size_t i = 0; i < cls.supplemental_entity_names.size(); ++i) {
                if (i > 0) names_joined.push_back('\n');
                names_joined.append(cls.supplemental_entity_names[i]);
            }
            if (!names_joined.empty()) {
                cls_out->supplemental_names_lines = hainbuch::dup_c_string(names_joined);
            }

            std::string reasons_joined;
            for (size_t i = 0; i < cls.ambiguity_reasons.size(); ++i) {
                if (i > 0) reasons_joined.push_back('\n');
                reasons_joined.append(cls.ambiguity_reasons[i]);
            }
            if (!reasons_joined.empty()) {
                cls_out->ambiguity_reasons_lines = hainbuch::dup_c_string(reasons_joined);
            }
        }
        if (supplemental_out != nullptr && supp_handle) {
            *supplemental_out = supp_handle.release();
        }
        return handle.release();
    } catch (const Standard_Failure& ex) {
        if (err_out != nullptr) {
            *err_out = hainbuch::dup_c_string(
                std::string("E_IO|OCCT STEP import error: ") + hainbuch::occt_err_msg(ex));
        }
        return nullptr;
    } catch (const std::exception& ex) {
        if (err_out != nullptr) {
            *err_out = hainbuch::dup_c_string(ex.what());
        }
        return nullptr;
    } catch (...) {
        if (err_out != nullptr) {
            *err_out = hainbuch::dup_c_string("E_IO|Unknown C++ exception in hainbuch_import_step_classified");
        }
        return nullptr;
    }
}

hainbuch::ShapeHandle* hainbuch_import_step_classified(
    const char* path_utf8,
    StepImportClassificationC* cls_out,
    char** err_out) {
    return hainbuch_import_step_classified_with_supplemental(path_utf8, cls_out, nullptr, err_out);
}

bool hainbuch_export_step_ap242_semantic_pmi_ext(
    const hainbuch::ShapeHandle* shape,
    const char* path_utf8,
    const char* part_name_utf8,
    const PmiGdtExtC* gdts,
    size_t n_gdts,
    const PmiDatumExtC* datums,
    size_t n_datums,
    const PmiDimExtC* dims,
    size_t n_dims,
    char** err_out) {
    if (err_out != nullptr) {
        *err_out = nullptr;
    }
    if (shape == nullptr) {
        if (err_out != nullptr) {
            *err_out = hainbuch::dup_c_string("E_NULL_SHAPE|Null shape pointer passed to AP242 PMI export");
        }
        return false;
    }
    if (path_utf8 == nullptr || path_utf8[0] == '\0') {
        if (err_out != nullptr) {
            *err_out = hainbuch::dup_c_string("E_INVALID_INPUT|STEP export path cannot be empty");
        }
        return false;
    }
    try {
        std::vector<hainbuch::PmiGdtInputCpp> gdt_vec;
        gdt_vec.reserve(n_gdts);
        for (size_t i = 0; i < n_gdts; ++i) {
            hainbuch::PmiGdtInputCpp item;
            item.gdt_type = gdts[i].gdt_type;
            item.tolerance_mm = gdts[i].tolerance_mm;
            item.face_id = gdts[i].face_id;
            if (gdts[i].extra_face_ids != nullptr && gdts[i].extra_face_count > 0) {
                item.extra_face_ids.assign(
                    gdts[i].extra_face_ids,
                    gdts[i].extra_face_ids + gdts[i].extra_face_count);
            }
            item.datum_letter = (gdts[i].datum_letter != nullptr) ? std::string(gdts[i].datum_letter) : std::string();
            item.note = (gdts[i].note != nullptr) ? std::string(gdts[i].note) : std::string();
            item.modifier_bits = gdts[i].modifier_bits;
            gdt_vec.push_back(std::move(item));
        }

        std::vector<hainbuch::PmiDatumInputCpp> datum_vec;
        datum_vec.reserve(n_datums);
        for (size_t i = 0; i < n_datums; ++i) {
            hainbuch::PmiDatumInputCpp item;
            item.letter = (datums[i].letter != nullptr) ? std::string(datums[i].letter) : std::string();
            item.face_id = datums[i].face_id;
            datum_vec.push_back(std::move(item));
        }

        std::vector<hainbuch::PmiDimInputCpp> dim_vec;
        dim_vec.reserve(n_dims);
        for (size_t i = 0; i < n_dims; ++i) {
            hainbuch::PmiDimInputCpp item;
            item.dim_kind = dims[i].dim_kind;
            item.name = (dims[i].name != nullptr) ? std::string(dims[i].name) : std::string();
            if (dims[i].first_face_ids != nullptr && dims[i].first_face_count > 0) {
                item.first_face_ids.assign(
                    dims[i].first_face_ids,
                    dims[i].first_face_ids + dims[i].first_face_count);
            }
            if (dims[i].second_face_ids != nullptr && dims[i].second_face_count > 0) {
                item.second_face_ids.assign(
                    dims[i].second_face_ids,
                    dims[i].second_face_ids + dims[i].second_face_count);
            }
            item.has_nominal = dims[i].has_nominal != 0;
            item.nominal_si = dims[i].nominal_si;
            item.has_plus_minus = dims[i].has_plus_minus != 0;
            item.lower_tol_si = dims[i].lower_tol_si;
            item.upper_tol_si = dims[i].upper_tol_si;
            item.has_range = dims[i].has_range != 0;
            item.lower_limit_si = dims[i].lower_limit_si;
            item.upper_limit_si = dims[i].upper_limit_si;
            dim_vec.push_back(std::move(item));
        }

        std::string pname = (part_name_utf8 != nullptr) ? std::string(part_name_utf8) : std::string();
        hainbuch::export_step_ap242_semantic_pmi_impl(
            *shape,
            std::string(path_utf8),
            pname,
            gdt_vec,
            datum_vec,
            dim_vec);
        return true;
    } catch (const Standard_Failure& ex) {
        if (err_out != nullptr) {
            *err_out = hainbuch::dup_c_string(
                std::string("E_IO|OCCT STEP AP242 PMI export error: ") + hainbuch::occt_err_msg(ex));
        }
        return false;
    } catch (const std::exception& ex) {
        if (err_out != nullptr) {
            *err_out = hainbuch::dup_c_string(ex.what());
        }
        return false;
    } catch (...) {
        if (err_out != nullptr) {
            *err_out = hainbuch::dup_c_string("E_IO|Unknown C++ exception in hainbuch_export_step_ap242_semantic_pmi_ext");
        }
        return false;
    }
}

hainbuch::ShapeHandle* hainbuch_import_brep_ascii(
    const char* brep_utf8,
    char** err_out) {
    if (err_out != nullptr) {
        *err_out = nullptr;
    }
    if (brep_utf8 == nullptr || brep_utf8[0] == '\0') {
        if (err_out != nullptr) {
            *err_out = hainbuch::dup_c_string("E_INVALID_INPUT|BREP ASCII payload cannot be empty");
        }
        return nullptr;
    }
    try {
        hainbuch::OcctScopedLock lock(hainbuch::g_occt_kernel_mutex, "ImportBrepAscii");
        std::istringstream iss(brep_utf8);
        iss.imbue(std::locale::classic());
        BRep_Builder builder;
        TopoDS_Shape s;
        BRepTools::Read(s, iss, builder);
        if (s.IsNull()) {
            if (err_out != nullptr) {
                *err_out = hainbuch::dup_c_string("E_IO|OCCT BREP ASCII read produced null shape");
            }
            return nullptr;
        }
        TopTools_IndexedMapOfShape solids;
        TopExp::MapShapes(s, TopAbs_SOLID, solids);
        std::unique_ptr<hainbuch::ShapeHandle> handle;
        if (solids.Extent() > 0) {
            handle = hainbuch::finalize_solid(s, "ImportBrepAscii");
        } else {
            try {
                handle = hainbuch::finalize_open_surface_shape(s, "ImportBrepAsciiSurface");
            } catch (...) {
                handle = std::make_unique<hainbuch::ShapeHandle>(s);
            }
        }
        return handle.release();
    } catch (const Standard_Failure& ex) {
        if (err_out != nullptr) {
            *err_out = hainbuch::dup_c_string(
                std::string("E_IO|OCCT BREP ASCII import error: ") + hainbuch::occt_err_msg(ex));
        }
        return nullptr;
    } catch (const std::exception& ex) {
        if (err_out != nullptr) {
            *err_out = hainbuch::dup_c_string(ex.what());
        }
        return nullptr;
    } catch (...) {
        if (err_out != nullptr) {
            *err_out = hainbuch::dup_c_string("E_IO|Unknown C++ exception in hainbuch_import_brep_ascii");
        }
        return nullptr;
    }
}

char* hainbuch_inspect_step_xcaf_pmi_json(const char* path_utf8, char** err_out) {
    if (err_out != nullptr) {
        *err_out = nullptr;
    }
    if (path_utf8 == nullptr || path_utf8[0] == '\0') {
        if (err_out != nullptr) {
            *err_out = hainbuch::dup_c_string("E_INVALID_INPUT|STEP path cannot be empty");
        }
        return nullptr;
    }
    try {
        std::string json = hainbuch::inspect_step_xcaf_pmi_json_impl(std::string(path_utf8));
        return hainbuch::dup_c_string(json);
    } catch (const Standard_Failure& ex) {
        if (err_out != nullptr) {
            *err_out = hainbuch::dup_c_string(
                std::string("E_IO|OCCT XCAF PMI inspect error: ") + hainbuch::occt_err_msg(ex));
        }
        return nullptr;
    } catch (const std::exception& ex) {
        if (err_out != nullptr) {
            *err_out = hainbuch::dup_c_string(ex.what());
        }
        return nullptr;
    } catch (...) {
        if (err_out != nullptr) {
            *err_out = hainbuch::dup_c_string("E_IO|Unknown C++ exception in hainbuch_inspect_step_xcaf_pmi_json");
        }
        return nullptr;
    }
}

void hainbuch_free_c_string(char* ptr) {
    std::free(ptr);
}

} // extern "C"
