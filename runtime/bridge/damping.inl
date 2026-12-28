// These powers use one exact time step and two damping settings.
struct Factors {
    btScalar dt, l, a, vl, va;
};
static thread_local Factors factors{};
if (!(timeStep > 0) || timeStep != factors.dt || m_linearDamping != factors.l ||
    m_angularDamping != factors.a) {
    factors = {timeStep, m_linearDamping, m_angularDamping,
               btPow(btScalar(1) - m_linearDamping, timeStep),
               btPow(btScalar(1) - m_angularDamping, timeStep)};
}
m_linearVelocity *= factors.vl;
m_angularVelocity *= factors.va;
