if (m_indexRightAxis == 0 && getNumWheels() == 4) {
    auto* wheels = &m_wheelInfo[0];
    auto& body = *m_chassisBody;
    const auto center = body.getCenterOfMassPosition();
    const auto forward = body.getCenterOfMassTransform().getBasis().getColumn(m_indexForwardAxis);
    const auto velocity = body.getLinearVelocity();
    const auto speed = 3.6f * velocity.length();
    m_currentVehicleSpeedKmHour = forward.dot(velocity) < 0 ? -speed : speed;
    // rayCast updates wheel positions and both world-space axes once.
    bool bundled = false;
#ifdef PS_WHEEL_PACKET
    if (typeid(*m_vehicleRaycaster) == typeid(btDefaultVehicleRaycaster)) {
        auto* world = static_cast<btDefaultVehicleRaycaster*>(m_vehicleRaycaster)->m_dynamicsWorld;
        auto* bp = world->getBroadphase();
        if (typeid(*bp) == typeid(btDbvtBroadphase)) {
            auto init = [&](int i) {
                auto& wheel = wheels[i];
                updateWheelTransformsWS(wheel, false);
                auto& ray = wheel.m_raycastInfo;
                const float len = wheel.getSuspensionRestLength() + wheel.m_wheelsRadius;
                ray.m_contactPointWS = ray.m_hardPointWS + ray.m_wheelDirectionWS * len;
                return Hit(ray.m_hardPointWS, ray.m_contactPointWS);
            };
            Hit hits[] = {init(0), init(1), init(2), init(3)};
            bundled = RayBundle(hits).cast(*static_cast<btDbvtBroadphase*>(bp), hits);
            if (bundled)
                for (int i = 0; i < 4; ++i) {
                    auto& wheel = wheels[i];
                    const auto& h = hits[i];
#ifdef POLYSIM_AUDIT
                    // Run four independent Bullet ray tests and compare exact hits.
                    Hit check(h.m_rayFromWorld, h.m_rayToWorld);
                    world->rayTest(h.m_rayFromWorld, h.m_rayToWorld, check);
                    if (check.m_collisionObject != h.m_collisionObject ||
                        std::memcmp(&check.m_closestHitFraction, &h.m_closestHitFraction, sizeof(float)) ||
                        (check.hasHit() && std::memcmp(&check.m_hitNormalWorld, &h.m_hitNormalWorld,
                                                       3 * sizeof(float))))
                        std::abort();
#endif
                    const float raylen = wheel.getSuspensionRestLength() + wheel.m_wheelsRadius;
                    float param = 0, depth = -1;
                    btVehicleRaycaster::btVehicleRaycasterResult rayResults;
                    auto* object = h.hasHit() ? btRigidBody::upcast(h.m_collisionObject) : nullptr;
                    if (object && object->hasContactResponse()) {
                        rayResults.m_distFraction = h.m_closestHitFraction;
                        rayResults.m_hitNormalInWorld = h.m_hitNormalWorld.normalized();
                        rayResults.m_hitPointInWorld.setInterpolate3(h.m_rayFromWorld, h.m_rayToWorld,
                                                                     h.m_closestHitFraction);
                    } else
                        object = nullptr;
                    /*PS_RESOLVE_RAY*/
                }
        }
    }
#endif
    if (!bundled)
        for (int i = 0; i < 4; ++i) rayCast(wheels[i]);
    const float mass = 1.0f / body.getInvMass();
    for (int i = 0; i < 4; ++i) {
        auto& w = wheels[i];
        const auto& ray = w.m_raycastInfo;
        float load = 0.0f;
        if (ray.m_isInContact) {
            const auto v = w.m_suspensionRelativeVelocity;
            const auto damping = v < 0 ? w.m_wheelsDampingCompression : w.m_wheelsDampingRelaxation;
            const auto sag = w.getSuspensionRestLength() - ray.m_suspensionLength;
            const auto spring = w.m_suspensionStiffness * sag * w.m_clippedInvContactDotSuspension;
            load = (spring - damping * v) * mass;
            if (load < 0) load = 0;
        }
        w.m_wheelsSuspensionForce = load;
        if (load > w.m_maxSuspensionForce) load = w.m_maxSuspensionForce;
        chassisImpulse(body, ray.m_contactNormalWS * load * step, ray.m_contactPointWS - center);
    }
    tireForces(wheels, body, step, m_indexUpAxis);
    for (int i = 0; i < 4; ++i) {
        auto& w = wheels[i];
        const auto& ray = w.m_raycastInfo;
        if (ray.m_isInContact) {
            const auto& normal = ray.m_contactNormalWS;
            const auto tangent = forward - normal * forward.dot(normal);
            const auto vel = body.getVelocityInLocalPoint(ray.m_hardPointWS - center);
            w.m_deltaRotation = (tangent.dot(vel) * step) / w.m_wheelsRadius;
        }
        w.m_rotation += w.m_deltaRotation;
        w.m_deltaRotation *= 0.99f;
    }
    return;
}
