// PolySim modification. Specialize the immutable 12-corner hull and triangle.
#include "BulletCollision/CollisionShapes/btConvexHullShape.h"
#include "BulletCollision/CollisionShapes/btTriangleShape.h"
static inline btVector3 polysimHull(const btConvexShape* shape, const btVector3& dir) {
    if (shape->getShapeType() == CONVEX_HULL_SHAPE_PROXYTYPE) {
        const auto* hull = static_cast<const btConvexHullShape*>(shape);
        if (hull->getNumPoints() == 12) {
            const auto& scale = hull->getLocalScalingNV();
            const auto* points = hull->getUnscaledPoints();
            const btVector3 d = dir * scale;
            float score[12];
            for (int i = 0; i < 12; ++i) score[i] = points[i].dot(d);
            float best[4] = {-SIMD_INFINITY, -SIMD_INFINITY, -SIMD_INFINITY, -SIMD_INFINITY};
            for (int i = 0; i < 12; ++i)
                if (score[i] > best[i % 4]) best[i % 4] = score[i];
            float maxScore = btMax(btMax(best[0],best[1]),btMax(best[2],best[3]));
            int winner = 0;
            for (int i = 11; i >= 0; --i) if (score[i] == maxScore) winner = i;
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
