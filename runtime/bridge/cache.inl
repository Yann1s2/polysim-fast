// Altered Bullet traversal for immutable PolyTrack static triangle meshes.
// Keep traversal decisions, never physics responses. Revisit leaves in the
// original order on reuse. Thread local storage avoids per-mesh contention.
#include <atomic>
#include <limits>
#include <cstdint>
#include <cmath>

namespace {
std::atomic<std::uint64_t> rayEpoch{1};
inline void invalidateQueryPaths() {
    rayEpoch.fetch_add(1, std::memory_order_release);
}

struct QueryPath {
    const btOptimizedBvhNode *tree;
    int count, visits, size;
    btVector3 above, below, bounds[2];
    int leaves[16];

    template<bool Ray>
    bool accepts(const btVector3& lo, const btVector3& hi,
                 const btVector3& origin, const btVector3& inv,
                 const unsigned sign[3], btScalar length) const {
        if (!((lo[0] > above[0]) & (lo[1] > above[1]) & (lo[2] > above[2]) &
              (hi[0] < below[0]) & (hi[1] < below[1]) & (hi[2] < below[2])))
            return false;

        // Shrinking slabs from all hit nodes into one can only increase
        // near distances and decrease far distances, for either sign.
        btScalar t;
        return TestAabbAgainstAabb2(lo,hi,bounds[0],bounds[1]) &&
               (!Ray || btRayAabb2(origin,inv,sign,bounds,t,0.0f,length));
    }
};
// Only consumed by the non-recursive wheel candidate collector directly
// after a ray query. The caller copies the four bounds before the next query.
thread_local const QueryPath* lastRay = nullptr;
struct Cache {
    std::uint64_t epoch;
    bool replaying;
    int next;
    QueryPath paths[8];
};

inline bool finite3(const btVector3& v) {
    return std::isfinite(v[0]) & std::isfinite(v[1]) & std::isfinite(v[2]);
}

template<bool Ray>
bool cachedQuery(const btOptimizedBvhNode *tree, int count,
               btNodeOverlapCallback* cb, const btVector3& origin, const btVector3& to) {
    btVector3 lo=origin, hi=to, inv(0,0,0);
    btScalar length=0;
    unsigned sign[3]={};
    if constexpr (Ray) {
        btVector3 d=to-origin;
        d.normalize();
        length=d.dot(to-origin);
        for(int i=0;i<3;++i) {
            inv[i]=d[i]==0 ? btScalar(BT_LARGE_FLOAT) : 1.0f/d[i];
            sign[i]=inv[i]<0;
        }
        if (!(length>0 && std::isfinite(length) && finite3(inv) && inv[0] && inv[1] && inv[2])) return false;
        hi=origin;
        lo.setMin(to);
        hi.setMax(to);
    } else if (!finite3(lo) || !finite3(hi)) {
        return false;
    }

    // Separate thread-local storage for ray and AABB traversals.
    static thread_local Cache cache{};
    if (cache.replaying) return false;
    const std::uint64_t generation=rayEpoch.load(std::memory_order_acquire);
    if (cache.epoch!=generation) {
        for(auto& p: cache.paths) p.tree=nullptr;
        cache.epoch=generation;
    }
    for (const auto& p : cache.paths) {
        if (p.tree==tree && p.count==count && p.accepts<Ray>(lo,hi,origin,inv,sign,length)) {
            if (maxIterations<p.visits) maxIterations=p.visits;
            if constexpr (Ray) lastRay = &p;
            // Nested traversal must not overwrite this path while in use.
            struct Guard {
                bool& flag;
                explicit Guard(bool& f) : flag(f) { flag=true; }
                ~Guard() { flag=false; }
            } guard(cache.replaying);
            for (int i=0;i<p.size;++i) {
                const auto& n=tree[p.leaves[i]];
                cb->processNode(n.m_subPart,n.m_triangleIndex);
            }
            return true;
        }
    }

    constexpr float inf=std::numeric_limits<float>::infinity();
    QueryPath p{};
    p.tree=tree;
    p.count=count;
    p.above=p.bounds[0]=btVector3(-inf,-inf,-inf);
    p.below=p.bounds[1]=btVector3(inf,inf,inf);
    bool reusable=true;
    for (int i=0;i<count;) {
        const auto& n=tree[i];
        const btVector3& mn=n.m_aabbMinOrg;
        const btVector3& mx=n.m_aabbMaxOrg;
        bool hit=false;
        ++p.visits;
        if (lo[1]>mx[1]) p.above[1]=btMax(p.above[1],mx[1]);
        else if (lo[2]>mx[2]) p.above[2]=btMax(p.above[2],mx[2]);
        else if (hi[2]<mn[2]) p.below[2]=btMin(p.below[2],mn[2]);
        else if (lo[0]>mx[0]) p.above[0]=btMax(p.above[0],mx[0]);
        else if (hi[0]<mn[0]) p.below[0]=btMin(p.below[0],mn[0]);
        else if (hi[1]<mn[1]) p.below[1]=btMin(p.below[1],mn[1]);
        else {
            btScalar t;
            btVector3 bounds[2]={mn,mx};
            if (!Ray || btRayAabb2(origin,inv,sign,bounds,t,0.0f,length)) {
                hit=true;
                p.bounds[0].setMax(mn);
                p.bounds[1].setMin(mx);
                reusable &= finite3(mn) & finite3(mx);
                if (n.m_escapeIndex==-1) {
                    if (p.size<16) p.leaves[p.size++]=i;
                    else reusable=false;
                    cb->processNode(n.m_subPart,n.m_triangleIndex);
                }
            } else reusable=false;
        }
        i+=hit || n.m_escapeIndex==-1 ? 1 : n.m_escapeIndex;
    }
    if (maxIterations<p.visits) maxIterations=p.visits;
    if (reusable && cache.epoch==generation) {
        cache.paths[cache.next]=p;
        if constexpr (Ray) lastRay = &cache.paths[cache.next];
        cache.next=(cache.next+1)%8;
    }
    return true;
}
}

extern "C" bool psLastRay(btVector3* out) {
    if (!lastRay) return false;
    out[0] = lastRay->above;
    out[1] = lastRay->below;
    out[2] = lastRay->bounds[0];
    out[3] = lastRay->bounds[1];
    return true;
}

extern "C" std::uint64_t psGeometryEpoch() {
    return rayEpoch.load(std::memory_order_acquire);
}
