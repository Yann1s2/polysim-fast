// Use the upstream replay reader and its output checks in both binaries.
// Link each engine separately. Neither executable uses Rust or the game WASM.
#define main upstream_replay_main
#include "replay.cpp"
#undef main

#ifndef PT_REPLAY_SIMULATION
namespace pt { class Simulation; }
extern "C" {
int ps_pd_new(pt::Simulation**, char*) noexcept;
void ps_pd_drop(pt::Simulation*) noexcept;
int ps_pd_hull(pt::Simulation*, float, const float*, size_t, char*) noexcept;
int ps_pd_part(pt::Simulation*, int, const float*, size_t, int, const float*, const float*, char*) noexcept;
int ps_pd_car(pt::Simulation*, int, const float*, size_t, const float*, const uint8_t*, int,
              const float*, const float*, char*) noexcept;
int ps_pd_delete(pt::Simulation*, int, char*) noexcept;
int ps_pd_step(pt::Simulation*, int, unsigned, unsigned, uint8_t*, char*) noexcept;
int ps_pd_test(int*, char*) noexcept;
}

struct Bundle {
    char error[256]{};
    pt::Simulation* sim = nullptr;

    void check(int rc) {
        if (rc) throw std::runtime_error(error);
    }
    Bundle() { check(ps_pd_new(&sim, error)); }
    ~Bundle() { ps_pd_drop(sim); }
    Bundle(const Bundle&) = delete;
    Bundle& operator=(const Bundle&) = delete;
    void initShape(float mass, const float* points, size_t n) {
        check(ps_pd_hull(sim, mass, points, n, error));
    }
    void addPart(int id, const float* pts, size_t n, int kind, const float* detector, bool, const float*) {
        check(ps_pd_part(sim, id, pts, n, kind, detector, detector + 3, error));
    }
    void createCar(int id, const float* terrain, size_t n, const float* origin, const uint8_t* parts,
                   int count, const float* start, const float* rotation) {
        check(ps_pd_car(sim, id, terrain, n, origin, parts, count, start, rotation, error));
    }
    void deleteCar(int id) { check(ps_pd_delete(sim, id, error)); }
    void update(int id, uint8_t keys, uint8_t* out) { check(ps_pd_step(sim, id, keys, 1, out, error)); }
    bool determinism() {
        int ok = 0;
        check(ps_pd_test(&ok, error));
        return ok != 0;
    }
};
#endif

int main(int argc, char** argv) {
    if (argc != 2) return 2;
    std::ifstream in(argv[1], std::ios::binary);
    std::vector<uint8_t> trace{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
    if (trace.size() < 8 || std::memcmp(trace.data(), "PTTRACE1", 8)) return 2;
    using Clock = std::chrono::steady_clock;
    const auto begin = Clock::now();
#ifdef PT_REPLAY_SIMULATION
    SimApi api;
#else
    Bundle api;
#endif
    const auto result = replay(api, trace, true, false);
    const auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - begin);
    if (result.failures || result.frames != 220000) return 1;
    std::printf("%lld\n", static_cast<long long>(elapsed.count()));
}
