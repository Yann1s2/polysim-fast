// A vehicle with no contact rows and no joints has no solver deltas.
// Keep both additions, including +0, and preserve external impulse order.
if (m_nonStaticRigidBodies.size() == 1 && !getNumConstraints() &&
    !(solverInfo.m_solverMode & SOLVER_RANDMIZE_ORDER)) {
    btRigidBody* car = m_nonStaticRigidBodies[0];
    bool free = car->getActivationState() == DISABLE_DEACTIVATION && !car->isStaticOrKinematicObject() &&
                car->getInvMass() != 0 && !(car->getFlags() & BT_ENABLE_GYROPSCOPIC_FORCE);
    auto* dispatcher = getDispatcher();
    for (int i = 0; free && i < dispatcher->getNumManifolds(); ++i) {
        free = !dispatcher->getManifoldByIndexInternal(i)->getNumContacts();
    }
    if (free) {
        const auto dt = solverInfo.m_timeStep;
        const btVector3 zero(0, 0, 0);
        const auto impulse = car->getTotalForce() * car->getInvMass() * dt;
        const auto torque = car->getTotalTorque() * car->getInvInertiaTensorWorld() * dt;
        car->setLinearVelocity((car->getLinearVelocity() + zero) + impulse);
        car->setAngularVelocity((car->getAngularVelocity() + zero) + torque);
        car->setCompanionId(-1);
        return;
    }
}
