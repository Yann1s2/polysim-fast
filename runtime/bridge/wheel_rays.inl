#if defined(__aarch64__) && defined(__ARM_NEON) && !defined(BT_USE_DOUBLE_PRECISION) &&                  \
    !defined(BT_USE_NEON) && !defined(__FAST_MATH__)
#define PS_WHEEL_PACKET 1
// Four rays share one walk of the broadphase tree. A mask per node keeps
// each wheel's own strict slab test and the traversal order of each ray.
#include "BulletCollision/BroadphaseCollision/btDbvtBroadphase.h"
#include "BulletCollision/CollisionShapes/btBvhTriangleMeshShape.h"
#include "BulletCollision/NarrowPhaseCollision/btRaycastCallback.h"
#include <arm_neon.h>
#include "BulletCollision/CollisionShapes/btTriangleMesh.h"
#include "BulletCollision/CollisionShapes/btOptimizedBvh.h"
#include <cstdint>
extern "C" std::uint64_t psGeometryEpoch();
extern "C" bool psLastRay(btVector3*);
#include <typeinfo>
namespace {
using Lane = float32x4_t;
using Mask = uint32x4_t;
using Hit = btCollisionWorld::ClosestRayResultCallback;
struct Surface final : btTriangleRaycastCallback {
    Hit& hit;
    const btCollisionObject* body;
    Surface(Hit& h, const btCollisionObject* b, const btTransform& inv)
        : btTriangleRaycastCallback(inv(h.m_rayFromWorld), inv(h.m_rayToWorld)), hit(h), body(b) {
        m_hitFraction = h.m_closestHitFraction;
    }
    float reportHit(const btVector3& n, float t, int, int) override {
        hit.m_collisionObject = body;
        hit.m_hitNormalWorld = body->getWorldTransform().getBasis() * n;
        return hit.m_closestHitFraction = t;
    }
};
// Each lane retains its own leaf sequence. A ninth triangle switches
// the whole query to the original callback before any hit is committed.
struct WheelLeaves final : btNodeOverlapCallback {
    int count;
    int ids[8];
    void processNode(int part, int triangle) override {
        if (part != 0 || count >= 8)
            count = 9;
        else
            ids[count++] = triangle;
    }
};
struct WheelVector {
    Lane x, y, z;
    static WheelVector gather(const btVector3& a, const btVector3& b, const btVector3& c,
                              const btVector3& d) {
        return {{a.x(), b.x(), c.x(), d.x()}, {a.y(), b.y(), c.y(), d.y()}, {a.z(), b.z(), c.z(), d.z()}};
    }
    WheelVector operator-(WheelVector b) const { return {x - b.x, y - b.y, z - b.z}; }
    WheelVector cross(WheelVector b) const {
        return {y * b.z - z * b.y, z * b.x - x * b.z, x * b.y - y * b.x};
    }
    Lane dot(WheelVector b) const { return (x * b.x + y * b.y) + z * b.z; }
    static WheelVector lerp(WheelVector a, WheelVector b, Lane t) {
        const auto s = vdupq_n_f32(1) - t;
        return {s * a.x + t * b.x, s * a.y + t * b.y, s * a.z + t * b.z};
    }
};

struct TriangleGroup {
    WheelVector u, v, w, n;
    Lane plane, tol;
    Mask active;
};
struct WheelTriangles {
    std::uint64_t epoch;
    const btBvhTriangleMeshShape* mesh;
    unsigned size;
    WheelVector above, below, min, max;
    TriangleGroup groups[8];

    // Same strict separating bounds and inclusive slabs as QueryPath.
    // All four paths must pass independently, including their ray lengths.
    bool valid(WheelVector from, WheelVector to) const {
        const auto d = to - from;
        const auto one = vdupq_n_f32(1);
        const auto scale = one / vsqrtq_f32(d.dot(d));
        const WheelVector dir = {d.x * scale, d.y * scale, d.z * scale};
        const auto length = dir.dot(d);
        const auto inf = vdupq_n_f32(__builtin_inff());
        auto ok = vcgtzq_f32(length) & vcltq_f32(length, inf);
        Lane enter{}, exit{};
        auto axis = [&](Lane f, Lane t, Lane unit, Lane a, Lane b, Lane mn, Lane mx, bool first) {
            const Lane lower = vminq_f32(f, t), upper = vmaxq_f32(f, t);
            ok &= vcgtq_f32(lower, a) & vcltq_f32(upper, b) & vcleq_f32(lower, mx) & vcgeq_f32(upper, mn);
            const auto zero = vceqzq_f32(unit);
            const auto inv =
                vbslq_f32(zero, vdupq_n_f32(BT_LARGE_FLOAT), one / vbslq_f32(zero, one, unit));
            ok &= vcltq_f32(vabsq_f32(inv), inf) & ~vceqzq_f32(inv);
            const auto neg = vcltzq_f32(inv);
            const auto n = (vbslq_f32(neg, mx, mn) - f) * inv;
            const auto x = (vbslq_f32(neg, mn, mx) - f) * inv;
            if (first) {
                enter = n;
                exit = x;
            } else {
                ok &= vcleq_f32(enter, x) & vcleq_f32(n, exit);
                enter = vmaxq_f32(enter, n);
                exit = vminq_f32(exit, x);
            }
        };
        axis(from.x, to.x, dir.x, above.x, below.x, min.x, max.x, true);
        axis(from.y, to.y, dir.y, above.y, below.y, min.y, max.y, false);
        axis(from.z, to.z, dir.z, above.z, below.z, min.z, max.z, false);
        return vminvq_u32(ok & vcltq_f32(enter, length) & vcgtzq_f32(exit));
    }

    __attribute__((noinline)) bool refresh(btBvhTriangleMeshShape* shape, const btVector3* start,
                                           const btVector3* end) {
        mesh = nullptr;
        const auto* input = shape->getMeshInterface();
        if (typeid(*input) != typeid(btTriangleMesh)) return false;
        const auto* storage = static_cast<const btTriangleMesh*>(input);
        const auto& scale = input->getScaling();
        if (!(scale.x() == 1 && scale.y() == 1 && scale.z() == 1) ||
            !storage->getUse4componentVertices() || !storage->getUse32bitIndices())
            return false;
        const auto& array = storage->getIndexedMeshArray();
        if (array.size() != 1) return false;
        const auto& part = array[0];
        if (part.m_vertexStride != sizeof(btVector3) ||
            part.m_triangleIndexStride != 3 * sizeof(unsigned) || part.m_indexType != PHY_INTEGER ||
            part.m_vertexType != PHY_FLOAT || !part.m_vertexBase || !part.m_triangleIndexBase)
            return false;
        const auto* vertices = reinterpret_cast<const btVector3*>(part.m_vertexBase);
        const auto* indices = reinterpret_cast<const unsigned*>(part.m_triangleIndexBase);
        auto* tree = shape->getOptimizedBvh();
        WheelLeaves list[4];
        btVector3 proof[4][4];
        bool reusable = true;
        size = 0;
        for (int i = 0; i < 4; ++i) {
            list[i].count = 0;
            tree->reportRayOverlappingNodex(&list[i], start[i], end[i]);
            if (list[i].count > 8) return false;
            reusable &= psLastRay(proof[i]);
            if (size < static_cast<unsigned>(list[i].count)) size = list[i].count;
        }
        for (unsigned k = 0; k < size; k++) {
            auto& g = groups[k];
            const unsigned* ids[4];
            for (int i = 0; i < 4; ++i) {
                g.active[i] = k < static_cast<unsigned>(list[i].count) ? ~0u : 0;
                ids[i] = indices + (g.active[i] ? 3 * list[i].ids[k] : 0);
            }
            auto get = [&](unsigned p) {
                return WheelVector::gather(vertices[ids[0][p]], vertices[ids[1][p]], vertices[ids[2][p]],
                                           vertices[ids[3][p]]);
            };
            g.u = get(0);
            g.v = get(1);
            g.w = get(2);
            g.n = (g.v - g.u).cross(g.w - g.u);
            g.plane = g.u.dot(g.n);
            g.tol = g.n.dot(g.n) * vdupq_n_f32(-0.0001f);
        }
        // For slab-only misses or nonfinite bounds the captured triangles
        // are valid for this request only. Keep the mesh key empty.
        if (reusable) {
            auto bound = [&](int i) {
                return WheelVector::gather(proof[0][i], proof[1][i], proof[2][i], proof[3][i]);
            };
            above = bound(0);
            below = bound(1);
            min = bound(2);
            max = bound(3);
            epoch = psGeometryEpoch();
            mesh = shape;
        }
        return true;
    }
};

bool testFaces(btBvhTriangleMeshShape* mesh, const btCollisionObject* body, Hit (&hits)[4]) {
    const auto inverse = body->getWorldTransform().inverse();
    btVector3 start[4], end[4];
    Lane best;
    for (int i = 0; i < 4; ++i) {
        start[i] = inverse(hits[i].m_rayFromWorld);
        end[i] = inverse(hits[i].m_rayToWorld);
        best[i] = hits[i].m_closestHitFraction;
        if (best[i] == 0) return false;
    }
    const auto from = WheelVector::gather(start[0], start[1], start[2], start[3]);
    const auto to = WheelVector::gather(end[0], end[1], end[2], end[3]);
    static thread_local WheelTriangles pools[4]{};
    auto& cache = pools[(reinterpret_cast<std::uintptr_t>(mesh) >> 6) & 3];
    if (cache.epoch != psGeometryEpoch() || cache.mesh != mesh || !cache.valid(from, to)) {
        if (!cache.refresh(mesh, start, end)) return false;
    }
    // Evaluate the original per-face operations in lane order, retaining
    // the earliest equal hit. Only the winning normal reaches the body.
    const auto prior = best;
    WheelVector normal{};
    Mask flip{};
    for (unsigned k = 0; k < cache.size; k++) {
        const auto& g = cache.groups[k];
        const auto& u = g.u;
        const auto& v = g.v;
        const auto& w = g.w;
        const auto& n = g.n;
        const auto plane = g.plane, tol = g.tol;
        const auto active = g.active;
        const auto a = n.dot(from) - plane, b = n.dot(to) - plane;
        const auto crossing = active & ~vcgezq_f32(a * b);
        if (!vmaxvq_u32(crossing)) continue;
        const auto t = a / vbslq_f32(crossing, a - b, vdupq_n_f32(1));
        const auto closer = crossing & vcltq_f32(t, best);
        if (!vmaxvq_u32(closer)) continue;

        const auto p = WheelVector::lerp(from, to, t);
        const auto r = u - p, s = v - p, z = w - p;
        const auto inside = closer & vcgeq_f32(r.cross(s).dot(n), tol) &
                            vcgeq_f32(s.cross(z).dot(n), tol) & vcgeq_f32(z.cross(r).dot(n), tol);
        best = vbslq_f32(inside, t, best);
        flip = vbslq_u32(inside, vclezq_f32(a), flip);
        auto save = [&](Lane val, Lane prev) { return vbslq_f32(inside, val, prev); };
        normal = {save(n.x, normal.x), save(n.y, normal.y), save(n.z, normal.z)};
    }
    for (int i = 0; i < 4; ++i)
        if (best[i] < prior[i]) {
            const btVector3 n(normal.x[i], normal.y[i], normal.z[i]);
            hits[i].m_collisionObject = body;
            hits[i].m_hitNormalWorld =
                body->getWorldTransform().getBasis() * (flip[i] ? -n.normalized() : n.normalized());
            hits[i].m_closestHitFraction = best[i];
        }
    return true;
}

struct RayBundle {
    Lane start[3], inv[3], dist;
    static Lane dot(const Lane (&a)[3], const Lane (&b)[3]) {
        return (a[0] * b[0] + a[1] * b[1]) + a[2] * b[2];
    }
    RayBundle(const Hit (&h)[4]) {
        Lane delta[3], dir[3];
        for (int a = 0; a < 3; ++a) {
            start[a] = Lane{h[0].m_rayFromWorld[a], h[1].m_rayFromWorld[a], h[2].m_rayFromWorld[a],
                            h[3].m_rayFromWorld[a]};
            delta[a] = Lane{h[0].m_rayToWorld[a], h[1].m_rayToWorld[a], h[2].m_rayToWorld[a],
                            h[3].m_rayToWorld[a]} -
                       start[a];
        }
        const auto one = vdupq_n_f32(1);
        const auto norm = one / vsqrtq_f32(dot(delta, delta));
        for (int i = 0; i < 3; ++i) {
            dir[i] = delta[i] * norm;
            auto zero = vceqzq_f32(dir[i]);
            inv[i] = vbslq_f32(zero, vdupq_n_f32(BT_LARGE_FLOAT), one / vbslq_f32(zero, one, dir[i]));
        }
        dist = dot(dir, delta);
    }
    Mask overlap(const btDbvtNode* node, Mask allow) const {
        Lane near[3], far[3];
        for (int i = 0; i < 3; ++i) {
            const auto lower = vdupq_n_f32(node->volume.Mins()[i]);
            const auto upper = vdupq_n_f32(node->volume.Maxs()[i]);
            auto neg = vcltzq_f32(inv[i]);
            near[i] = (vbslq_f32(neg, upper, lower) - start[i]) * inv[i];
            far[i] = (vbslq_f32(neg, lower, upper) - start[i]) * inv[i];
        }
        Lane a = near[0], b = far[0];
        for (int i = 1; i < 3; ++i) {
            allow &= ~(vcgtq_f32(a, far[i]) | vcgtq_f32(near[i], b));
            a = vbslq_f32(vcgtq_f32(near[i], a), near[i], a);
            b = vbslq_f32(vcltq_f32(far[i], b), far[i], b);
        }
        return allow & vcltq_f32(a, dist) & vcgtzq_f32(b);
    }
    bool cast(btDbvtBroadphase& bp, Hit (&hits)[4]) const {
        struct Frame {
            const btDbvtNode* n;
            Mask mask;
        };
        Frame stack[32];
        for (const auto& set : bp.m_sets) {
            int top = 0;
            const auto* n = set.m_root;
            Mask mask = vdupq_n_u32(~0u);
            if (!n) continue;
            for (;;) {
                mask = overlap(n, mask);
                if (vmaxvq_u32(mask)) {
                    if (n->isinternal()) {
                        if (top == 32) return false;
                        stack[top++] = {n->childs[0], mask};
                        n = n->childs[1];
                        continue;
                    }
                    auto* proxy = static_cast<btDbvtProxy*>(n->data);
                    if (hits[0].needsCollision(proxy)) {
                        auto* body = static_cast<btCollisionObject*>(proxy->m_clientObject);
                        auto* shape = body->getCollisionShape();
                        if (shape->getShapeType() != TRIANGLE_MESH_SHAPE_PROXYTYPE) return false;
                        auto* mesh = static_cast<btBvhTriangleMeshShape*>(shape);
                        // Sparse hits and unsupported layouts use the scalar traversal.
                        if (!vminvq_u32(mask) || !testFaces(mesh, body, hits)) {
                            const auto inverse = body->getWorldTransform().inverse();
                            for (int i = 0; i < 4; ++i)
                                if (mask[i] && hits[i].m_closestHitFraction != 0) {
                                    Surface cb(hits[i], body, inverse);
                                    mesh->performRaycast(&cb, cb.m_from, cb.m_to);
                                }
                        }
                    }
                }
                if (!top) break;
                const auto& prev = stack[--top];
                n = prev.n;
                mask = prev.mask;
            }
        }
        return true;
    }
};
} // namespace
#endif
