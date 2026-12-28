// PolySim modification. Specialize the immutable 12-corner hull and triangle.
#include "BulletCollision/CollisionShapes/btConvexHullShape.h"
#include "BulletCollision/CollisionShapes/btTriangleShape.h"
// PolySim: parallel vertex projections, preserving scalar dot order.
#if defined(__aarch64__) && defined(__ARM_NEON) && !defined(BT_USE_DOUBLE_PRECISION)
#include <arm_neon.h>

// Evaluate four independent dots. Every lane still rounds after x+y and then
// after adding z. Build flags disable FMA contraction throughout this TU.
static inline float32x4_t polysimDots(const btVector3* p, const btVector3& d) {
    const auto a = vld1q_f32(p[0].m_floats);
    const auto b = vld1q_f32(p[1].m_floats);
    const auto c = vld1q_f32(p[2].m_floats);
    const auto last = vld1q_f32(p[3].m_floats);
    const auto xz1 = vuzp1q_f32(a, b), xz2 = vuzp1q_f32(c, last);
    const auto y1 = vuzp2q_f32(a, b), y2 = vuzp2q_f32(c, last);
    const auto x = vmulq_n_f32(vuzp1q_f32(xz1, xz2), d.x());
    const auto y = vmulq_n_f32(vuzp1q_f32(y1, y2), d.y());
    const auto z = vmulq_n_f32(vuzp2q_f32(xz1, xz2), d.z());
    return vaddq_f32(vaddq_f32(x, y), z);
}
#endif
static inline btVector3 polysimHull(const btConvexShape* shape, const btVector3& dir) {
    if (shape->getShapeType() == CONVEX_HULL_SHAPE_PROXYTYPE) {
        const auto* hull = static_cast<const btConvexHullShape*>(shape);
        if (hull->getNumPoints() == 12) {
            const auto& scale = hull->getLocalScalingNV();
            const auto* points = hull->getUnscaledPoints();
            const btVector3 d = dir * scale;

#if defined(__aarch64__) && defined(__ARM_NEON) && !defined(BT_USE_DOUBLE_PRECISION)
            const auto a = polysimDots(points, d);
            const auto b = polysimDots(points + 4, d);
            const auto c = polysimDots(points + 8, d);
            // First pick the earliest index per lane, then the lowest index
            // across the winning lanes. +0 and -0 compare equal as in Bullet.
            const auto ab = vmaxq_f32(a, b);
            const auto laneScore = vmaxq_f32(ab, c);
            const auto top = vmaxvq_f32(laneScore);
            if (__builtin_expect(top > -SIMD_INFINITY, 1)) {
                const uint32x4_t lane = {0, 1, 2, 3};
                const auto i = vandq_u32(vcgtq_f32(b, a), vdupq_n_u32(4));
                const auto group = vbslq_u32(vcgtq_f32(c, ab), vdupq_n_u32(8), i);
                const auto ranks = vorrq_u32(group, lane);
                const auto losers = vcltq_f32(laneScore, vdupq_n_f32(top));
                return points[vminvq_u32(vorrq_u32(ranks, losers))] * scale;
            }
            // Unordered or out-of-range scores take the existing scalar path.
#endif
            float score[12];
            for (int i = 0; i < 12; ++i) score[i] = points[i].dot(d);
            float best[4] = {-SIMD_INFINITY, -SIMD_INFINITY, -SIMD_INFINITY, -SIMD_INFINITY};
            for (int i = 0; i < 12; ++i)
                if (score[i] > best[i % 4]) best[i % 4] = score[i];
            float maxScore = btMax(btMax(best[0], best[1]), btMax(best[2], best[3]));
            int winner = 0;
            for (int i = 11; i >= 0; --i)
                if (score[i] == maxScore) winner = i;
            if (maxScore > -SIMD_INFINITY) return points[winner] * scale;
        }
    }
    return shape->localGetSupportVertexWithoutMarginNonVirtual(dir);
}

static inline btVector3 polysimTriangle(const btConvexShape* shape, const btVector3& d) {
    if (shape->getShapeType() == TRIANGLE_SHAPE_PROXYTYPE) {
        const auto* v = static_cast<const btTriangleShape*>(shape)->m_vertices1;
        const auto& point = v[d.dot3(v[0], v[1], v[2]).maxAxis()];
        return btVector3(point.x(), point.y(), point.z());
    }
    return shape->localGetSupportVertexWithoutMarginNonVirtual(d);
}
