// The headless simulation uses no wheel drawing transform. Tire friction
// consumes only the first column of the product, and only after a ray hit.
// Reuse the exact range reduction used by both scalar musl calls for large
// arguments. Smaller arguments stay on their original specialized paths.
#include <cmath>
#include <cstdlib>
#include <cstring>
extern "C" int pt_rem_pio2f(float, double*);
extern "C" float pt_sindf_kernel(double);
extern "C" float pt_cosdf_kernel(double);

namespace {
inline btMatrix3x3 wheelMatrix(const btVector3& axis, float radians) {
    const float x = radians * 0.5f;
    float s, c;
    if (x == 0) {
        s = x;
        c = 1;
    } else if (std::fabs(x) > 0x1.c463aap+2f && std::isfinite(x)) {
        double y;
        const int quadrant = pt_rem_pio2f(x, &y) & 3;
        const float a = pt_sindf_kernel(quadrant == 1 || quadrant == 2 ? -y : y);
        const float b = pt_cosdf_kernel(y);
        const float cosTerm = quadrant >= 2 ? -b : b;
        s = (quadrant & 1) ? cosTerm : a;
        c = (quadrant & 1) ? a : cosTerm;
    } else {
        s = btSin(x);
        c = btCos(x);
    }
    // The axle and direction are columns of the chassis rotation.
    // With zero steering the normalized scale is the same signed zero.
    const float scale = x == 0 && axis.length2() > 0 ? x : s / axis.length();
    return btMatrix3x3(btQuaternion(axis.x() * scale, axis.y() * scale, axis.z() * scale, c));
}

struct WheelBasis {
    const btWheelInfo* last = nullptr;
    btMatrix3x3 steering;
    btVector3 axle;
    static bool same(float a, float b) { return std::memcmp(&a, &b, sizeof(a)) == 0; }
    btVector3 get(const btWheelInfo& w) {
        // Both PolyTrack vehicles use identical suspension and axle axes
        // on all four wheels. Preserve the sign bit of zero angles.
        const auto& axis = w.m_raycastInfo.m_wheelAxleWS;
        if (last && same(w.m_steering, last->m_steering)) {
            if (same(w.m_rotation, last->m_rotation)) return axle;
        } else {
            steering = wheelMatrix(-w.m_raycastInfo.m_wheelDirectionWS, w.m_steering);
        }
        const auto spin = wheelMatrix(axis, -w.m_rotation);
        // Rotation about the axle still matters for the final rounded bits.
        const auto rotation = steering * spin;
        axle = btVector3(axis.dot(rotation[0]), axis.dot(rotation[1]), axis.dot(rotation[2]));
        last = &w;
        return axle;
    }
};

// Both simulation chassis have positive mass and unit linear factors.
// Preserve the order of Bullet's linear and angular impulse applications.
inline void chassisImpulse(btRigidBody& body, const btVector3& impulse, const btVector3& offset) {
    body.applyCentralImpulse(impulse);
    body.applyTorqueImpulse(offset.cross(impulse));
}

struct Tire {
    btVector3 offset, axle, forward;
    float longitudinal, lateral;
};

// rayCast always assigns Bullet's fixed zero-mass, zero-velocity body as
// ground. Its impulse contribution and the second Jacobian term vanish.
inline void tireForces(btWheelInfo* wheels, btRigidBody& body, float dt, int up) {
    const auto toBody = body.getCenterOfMassTransform().getBasis().transpose();
    const auto upAxis = body.getCenterOfMassTransform().getBasis().getColumn(up);
    Tire tires[4];
    WheelBasis basis;
    for (int i = 0; i < 4; ++i) {
        auto& w = wheels[i];
        const auto& ray = w.m_raycastInfo;
        w.m_skidInfo = 1.0f;
        if (!ray.m_groundObject) continue;
        const auto& normal = ray.m_contactNormalWS;
        auto& t = tires[i];
        t.offset = ray.m_contactPointWS - body.getCenterOfMassPosition();
        t.axle = basis.get(w);
        t.axle -= normal * t.axle.dot(normal);
        t.axle.normalize();
        const auto velocity = body.getVelocityInLocalPoint(t.offset);
        if (t.axle.length2() > 1.1f) {
            t.lateral = 0;
        } else {
            const auto j = toBody * t.offset.cross(t.axle);
            const auto diag = body.getInvMass() + (body.getInvInertiaDiagLocal() * j).dot(j);
            t.lateral = (-0.2f * t.axle.dot(velocity)) * (1.0f / diag);
        }
        t.lateral *= sideFrictionStiffness2;

        // Keep the original clamp for zero brake and degenerate contacts.
        t.forward = normal.cross(t.axle);
        t.forward.normalize();
        if (w.m_engineForce != 0) {
            t.longitudinal = w.m_engineForce * dt;
        } else {
            const auto denom = body.computeImpulseDenominator(ray.m_contactPointWS, t.forward);
            t.longitudinal = -t.forward.dot(velocity) * (1.0f / denom);
            const auto limit = w.m_brake ? w.m_brake : 0.0f;
            btSetMin(t.longitudinal, limit);
            btSetMax(t.longitudinal, -limit);
        }
        const auto limit = w.m_wheelsSuspensionForce * dt * w.m_frictionSlip;
        const auto x = t.longitudinal * 0.5f;
        const auto magnitude2 = x * x + t.lateral * t.lateral;
        if (magnitude2 > limit * limit) {
            w.m_skidInfo = limit / btSqrt(magnitude2);
            if (t.lateral != 0 && w.m_skidInfo < 1.0f) {
                t.longitudinal *= w.m_skidInfo;
                t.lateral *= w.m_skidInfo;
            }
        }
    }
    // Keep impulses separate from force calculation and preserve wheel order.
    for (int i = 0; i < 4; ++i) {
        const auto& w = wheels[i];
        if (!w.m_raycastInfo.m_groundObject) continue;
        const auto& t = tires[i];
        if (t.longitudinal != 0) chassisImpulse(body, t.forward * t.longitudinal, t.offset);
        if (t.lateral != 0) {
            const auto r = t.offset - upAxis * (upAxis.dot(t.offset) * (1.0f - w.m_rollInfluence));
            chassisImpulse(body, t.axle * t.lateral, r);
        }
    }
}
} // namespace
