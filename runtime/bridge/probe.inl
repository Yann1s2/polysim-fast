#if defined(__aarch64__) && defined(__ARM_NEON) && !defined(BT_USE_DOUBLE_PRECISION) &&                  \
    !defined(BT_USE_NEON) && !defined(__FAST_MATH__)
#define PS_CAR_PROBE 1
#include "BulletCollision/CollisionShapes/btConvexHullShape.h"
#include "BulletCollision/NarrowPhaseCollision/btVoronoiSimplexSolver.h"
#include <arm_neon.h>
#include <cstring>
#include <type_traits>
#ifdef POLYSIM_AUDIT
thread_local bool psCheckingSeparation = false;
#endif
namespace {
// The bridge uses Bullet 2.82 with scalar vectors, no FMA contraction,
// no perturbation queries and no custom handlers. Compute only the prefix
// through the triangle simplex, where an exact distance exit is cheap.
// Any potential contact or tetrahedron goes through the original dispatcher.
class CarProbe final : public btTriangleCallback {
    using V = btVector3;
    struct Group {
        float32x4_t x, y, z;

        void load(const V* points) {
            static_assert(sizeof(V) == 4 * sizeof(float) && std::is_trivially_copyable_v<V>);
            float packed[16];
            std::memcpy(packed, points, sizeof(packed));
            const auto q = vld4q_f32(packed);
            x = q.val[0];
            y = q.val[1];
            z = q.val[2];
        }

        // Four independent scalar projections with Bullet's grouping.
        float32x4_t dot(const V& d) const {
            const auto xy = vaddq_f32(vmulq_n_f32(x, d.x()), vmulq_n_f32(y, d.y()));
            return vaddq_f32(xy, vmulq_n_f32(z, d.z()));
        }

        float32x4_t relativeDot(const V& v, const V& d) const {
            return Group{vsubq_f32(x, vdupq_n_f32(v.x())), vsubq_f32(y, vdupq_n_f32(v.y())),
                         vsubq_f32(z, vdupq_n_f32(v.z()))}
                .dot(d);
        }
    };

    btConvexTriangleCallback& base;
    btTransform a, b;
    const btConvexHullShape* hull = nullptr;
    V bottom, up;
    float limit2, safe2;
    Group local[3], world[3];
    V vertices[12];
    bool ready = false;

    // All triangles in a mesh query share both transforms and the same
    // first support point on the hull. Do no preparation on an empty query.
    void prepare() {
        const V* points = hull->getUnscaledPoints();
        const auto& r = a.getBasis();
        const V& o = a.getOrigin();
        for (int i = 0; i < 3; ++i) {
            auto& q = local[i];
            q.load(points + 4 * i);
            world[i] = Group{vaddq_f32(q.dot(r[0]), vdupq_n_f32(o.x())),
                             vaddq_f32(q.dot(r[1]), vdupq_n_f32(o.y())),
                             vaddq_f32(q.dot(r[2]), vdupq_n_f32(o.z()))};
            const auto& w = world[i];
            const float32x4x4_t interleaved = {{w.x, w.y, w.z, vdupq_n_f32(0)}};
            float tmp[16];
            vst4q_f32(tmp, interleaved);
            std::memcpy(vertices + 4 * i, tmp, sizeof(tmp));
        }
        bottom = extreme(V(0, 1, 0));
        ready = true;
    }

    V extreme(const V& axis) const {
        const V d = (-axis) * a.getBasis();
        const auto x = local[0].dot(d), y = local[1].dot(d), z = local[2].dot(d);
        const auto xy = vmaxq_f32(x, y), top = vmaxq_f32(xy, z);
        const float m = vmaxvq_f32(top);
        if (!(m > -SIMD_INFINITY)) return V(NAN, NAN, NAN);
        // Take the first equal projection even across different lanes.
        const uint32x4_t lane = {0, 1, 2, 3};
        const auto second = vandq_u32(vcgtq_f32(y, x), vdupq_n_u32(4));
        const auto group = vbslq_u32(vcgtq_f32(z, xy), vdupq_n_u32(8), second);
        const auto losers = vcltq_f32(top, vdupq_n_f32(m));
        return vertices[vminvq_u32(vorrq_u32(vorrq_u32(group, lane), losers))];
    }

    V vertex(const V* tri, const V& d) const { return b(tri[d.dot3(tri[0], tri[1], tri[2]).maxAxis()]); }

    // Every direction either matches Bullet's next direction or Bullet
    // already stopped on a duplicate, invalid simplex or insufficient gain.
    // Those exits use the *previous* axis, already checked against safe2.
    // A small or nonfinite axis always takes the original path.
    bool separated(const V* tri) const {
        const V q0 = vertex(tri, up);
        const V w0 = bottom - q0;
        const float l0 = w0.length2();
        // Initial squared distance is 1e18 and limit >= .02, so this also
        // excludes early termination before the first one-point solve.
        if (!(l0 > safe2 && l0 < 1e12f)) return false;

        const V p1 = extreme(w0), q1 = vertex(tri, w0 * b.getBasis());
        const V w1 = p1 - q1;
        const float d1 = w0.dot(w1);
        if (d1 > 0 && d1 * d1 > l0 * limit2) return true;

        const V edge = w1 - w0;
        const float t = edge.dot(V(0, 0, 0) - w0), ee = edge.length2();
        if (!(t > 0 && t < ee)) return false; // vertex reduction
        const float s = t / ee;
        const V line = (bottom + s * (p1 - bottom)) - (q0 + s * (q1 - q0));
        const float l1 = line.length2();
        if (!(l1 > safe2 && l1 < 1e12f)) return false;

        const V p2 = extreme(line), q2 = vertex(tri, line * b.getBasis());
        const V w2 = p2 - q2;
        const float d2 = line.dot(w2);
        if (d2 > 0 && d2 * d2 > l1 * limit2) return true;

        // Reuse Bullet's own triangle cases and scalar barycentrics.
        btVoronoiSimplexSolver solver;
        btSubSimplexClosestResult bary;
        solver.closestPtPointTriangle(V(0, 0, 0), w0, w1, w2, bary);
        const float* v = bary.m_barycentricCoords;
        const V face = (bottom * v[0] + p1 * v[1] + p2 * v[2]) - (q0 * v[0] + q1 * v[1] + q2 * v[2]);
        const float l2 = face.length2();
        if (!(l2 > safe2 && l2 < 1e12f)) return false;

        // At the fourth query every possible selected vertex must pass
        // exactly the detector's distance test, including projection ties.
        const V last = vertex(tri, face * b.getBasis());
        const auto d = vminq_f32(world[0].relativeDot(last, face), world[1].relativeDot(last, face));
        const float d3 = vminvq_f32(vminq_f32(d, world[2].relativeDot(last, face)));
        return d3 > 0 && d3 * d3 > l2 * limit2;
    }

  public:
    CarProbe(btConvexTriangleCallback& original, const btCollisionObjectWrapper* car,
             const btCollisionObjectWrapper* mesh, float extra)
        : base(original), a(car->getWorldTransform()), b(mesh->getWorldTransform()) {
        const auto* shape = car->getCollisionShape();
        if (base.m_manifoldPtr->getNumContacts() ||
            shape->getShapeType() != CONVEX_HULL_SHAPE_PROXYTYPE ||
            mesh->getCollisionShape()->getShapeType() != TRIANGLE_MESH_SHAPE_PROXYTYPE)
            return;
        const auto* h = static_cast<const btConvexHullShape*>(shape);
        if (h->getNumPoints() != 12 || h->getConvexPolyhedron() || h->getLocalScalingNV() != V(1, 1, 1))
            return;
        const float margin = h->getMargin() + extra;
        const float limit = margin + base.m_manifoldPtr->getContactBreakingThreshold();
        if (!(margin >= .02f && limit >= margin && limit < 1.f)) return;
        limit2 = limit * limit;
        // len^2 > 2*(limit+margin)^2 is stronger than the final contact
        // test. A factor of sqrt(2) covers sqrt and reciprocal roundings
        // on these normal floats and excludes the .01 EPA branch.
        safe2 = 2.f * (limit + margin) * (limit + margin);
        const V origin = (a.getOrigin() + b.getOrigin()) * btScalar(.5);
        a.getOrigin() -= origin;
        b.getOrigin() -= origin;
        hull = h;
        up = V(0, 1, 0) * b.getBasis();
    }
    btTriangleCallback* callback() { return hull ? static_cast<btTriangleCallback*>(this) : &base; }
    void processTriangle(V* tri, int part, int index) override {
        if (!ready) prepare();
#ifdef POLYSIM_AUDIT
        psCheckingSeparation = separated(tri);
        base.processTriangle(tri, part, index);
        psCheckingSeparation = false;
#else
        if (!separated(tri)) base.processTriangle(tri, part, index);
#endif
    }
};
} // namespace
#endif
