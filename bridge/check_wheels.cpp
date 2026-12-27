#include <utility>
#include "btBulletDynamicsCommon.h"
#include "wheel_rays.inl"
#ifdef PS_WHEEL_PACKET
#include <cstdio>
#include <cstring>
#include <cmath>
// Recreate the mesh at the same address, changing the surface height.
// Cover opposite winding, duplicate distances, exact edges, a zero-length
// segment and rays with a prior hit. Compare only initialized components.
using V = btVector3;
int main() {
    unsigned count = 0, overflow = 0, valid = 0;
    for (int loop = 0; loop < 120; loop++) {
        btTriangleMesh tri;
        const float y = (loop % 4) * .05f;
        for (int i = 0; i < loop % 11 + 1; i++) {
            float h = y + (i % 4 == 2 ? .01f : 0);
            V a(-1, h, -1), b(+1, h, +1), c(1, h, -1);
            if (i % 4 == 1) c = V(-1, h, +1);
            if (i % 4 == 2) b = V(0, h + .012f, 1);
            if (i % 4 == 3) c = a;
            if ((i + loop) & 1)
                tri.addTriangle(a, b, c);
            else
                tri.addTriangle(b, a, c);
        }
        btBvhTriangleMeshShape mesh(&tri, false);
        btCollisionObject body;
        body.setCollisionShape(&mesh);
        btTransform t;
        t.setIdentity();
        body.setWorldTransform(t);
        for (int j = 0; j < 500; j++) {
            float p = float(j % 251 - 125) * .01f;
            V f[4] = {V(p, 1, p), V(p, 1, -p), V(1, 1, p), V(-0.0f, y, 0)};
            V e[4] = {V(p, -1, p), V(p + .01f, -1, -p), V(1, -1, p), V(+0.0f, -1, 0)};
            if (j % 13 == 0) std::swap(f[1], e[1]);
            if (j % 21 == 0) e[3] = f[3];
            if (j % 7 == 0) e[0][0] = std::nextafter(p, 1.f);
            Hit got[4] = {Hit(f[0], e[0]), Hit(f[1], e[1]), Hit(f[2], e[2]), Hit(f[3], e[3])};
            if (j % 19 == 0) got[2].m_closestHitFraction = .5f;
            if (!testFaces(&mesh, &body, got)) {
                ++overflow;
                continue;
            }
            for (int i = 0; i < 4; i++) {
                Hit want(f[i], e[i]);
                if (j % 19 == 0 && i == 2) want.m_closestHitFraction = .5f;
                Surface cb(want, &body, t.inverse());
                mesh.performRaycast(&cb, cb.m_from, cb.m_to);
                if (got[i].m_collisionObject != want.m_collisionObject ||
                    std::memcmp(&got[i].m_closestHitFraction, &want.m_closestHitFraction, 4) ||
                    (want.hasHit() &&
                     std::memcmp(&got[i].m_hitNormalWorld, &want.m_hitNormalWorld, 12))) {
                    printf("FAIL shape %d step %d lane %d\n", loop, j, i);
                    return 1;
                }
                ++count;
                valid += want.hasHit();
            }
        }
    }
    printf("%u exact comparisons, %u hits, %u packets deferred\n", count, valid, overflow);
    return (count == 188800 && valid == 68046 && overflow == 12800) ? 0 : 1;
}
#else
#error This diagnostic requires AArch64 NEON and scalar Bullet.
#endif
