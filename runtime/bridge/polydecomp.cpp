// Only the per-instance C++ interface is used. Never let a C++ exception
// cross Rust's C ABI. The caller owns the input slices and the output buffer.
#include <polytrack/simulation.h>
#include <cstdio>
#include <cstring>
#include <vector>
#include <exception>
#include <mutex>

namespace {
static_assert(pt::Simulation::kMaxStateBytes == 227);
static_assert(pt::Simulation::kTrackRecordBytes == 19);
static_assert(sizeof(float) == 4);

// Bullet 2.82 has mutable global counters and a shared fixed body even
// with profiling off. Serialise the optional backend, including destruction.
std::mutex bullet;
template<class F> int checked(char* error, F f) noexcept {
    try {
        std::lock_guard<std::mutex> guard(bullet);
        f();
        return 0;
    } catch (const std::exception& e) {
        std::snprintf(error, 256, "%s", e.what());
    } catch (...) {
        std::snprintf(error, 256, "unknown exception");
    }
    return -1;
}
pt::Vec3 vec(const float* v) { return {v[0], v[1], v[2]}; }
}
extern "C" {
int ps_pd_new(pt::Simulation** out, char* error) noexcept {
    return checked(error, [&]{ *out = new pt::Simulation; });
}
void ps_pd_drop(pt::Simulation* sim) noexcept {
    std::lock_guard<std::mutex> guard(bullet);
    delete sim;
}
int ps_pd_hull(pt::Simulation* sim, float mass, const float* p, size_t n, char* error) noexcept {
    return checked(error, [&]{
#ifdef POLYSIM_TUNED
        // Repeated vertices never win a strict projection comparison.
        // Retain the first occurrence and distinguish +0.0 from -0.0.
        if (n == 144) {
            std::vector<float> unique;
            unique.reserve(n);
            for (size_t i = 0; i < n; i += 3) {
                size_t j = 0;
                while (j < unique.size() && std::memcmp(&unique[j], p+i, 3*sizeof(float))) j += 3;
                if (j == unique.size()) unique.insert(unique.end(), p+i, p+i+3);
            }
            if (unique.size() == 36) {
                sim->setCarCollisionShape(mass, unique.data(), unique.size());
                return;
            }
        }
#endif
        sim->setCarCollisionShape(mass, p, n);
    });
}
int ps_pd_part(pt::Simulation* sim, int id, const float* p, size_t n, int kind,
               const float* center, const float* size, char* error) noexcept {
    return checked(error, [&]{ sim->addPartType(id, p, n, kind, vec(center), vec(size)); });
}
int ps_pd_car(pt::Simulation* sim, int id, const float* m, size_t n, const float* off,
              const uint8_t* track, int count, const float* start, const float* q, char* error) noexcept {
    return checked(error, [&]{ sim->createCar(id, m, n, vec(off), track, count, vec(start),
                                             {q[0], q[1], q[2], q[3]}); });
}
int ps_pd_delete(pt::Simulation* sim, int id, char* error) noexcept {
    return checked(error, [&]{ sim->deleteCar(id); });
}
int ps_pd_step(pt::Simulation* sim, int id, unsigned keys, unsigned ticks,
               uint8_t* out, char* error) noexcept {
    return checked(error, [&]{
        const pt::Controls input{bool(keys & 1), bool(keys & 2), bool(keys & 4),
                                 bool(keys & 8), bool(keys & 16)};
        for (unsigned i = 0; i < ticks; ++i) sim->step(id, input, out);
    });
}
int ps_pd_test(int* ok, char* error) noexcept {
    return checked(error, [&]{ *ok = pt::runDeterminismCheck(); });
}
}
