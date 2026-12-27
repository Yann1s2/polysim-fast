#include "btTriangleMesh.h"
#include <typeinfo>

// Direct single-subpart index access for the simulator's packed triangle arrays.
namespace {
struct DirectMeshNodes final : btNodeOverlapCallback {
    const btVector3* vertices;
    const unsigned* indices;
    btTriangleCallback* callback;
    DirectMeshNodes(btTriangleCallback* cb) : vertices(nullptr), indices(nullptr), callback(cb) {}
    bool bind(const btStridingMeshInterface* mesh) {
        if (typeid(*mesh) != typeid(btTriangleMesh)) return false;
        const auto* storage = static_cast<const btTriangleMesh*>(mesh);
        const auto& scale = mesh->getScaling();
        if (!(scale.x() == 1 && scale.y() == 1 && scale.z() == 1) ||
            !storage->getUse4componentVertices() || !storage->getUse32bitIndices())
            return false;
        const auto& array = storage->getIndexedMeshArray();
        if (array.size() != 1) return false;
        const auto& part = array[0];
        if (part.m_vertexStride != sizeof(btVector3) ||
            part.m_triangleIndexStride != 3 * sizeof(unsigned) || part.m_indexType != PHY_INTEGER ||
            part.m_vertexType != PHY_FLOAT || !part.m_vertexBase || !part.m_triangleIndexBase)
            return false;
        vertices = reinterpret_cast<const btVector3*>(part.m_vertexBase);
        indices = reinterpret_cast<const unsigned*>(part.m_triangleIndexBase);
        return true;
    }
    void processNode(int part, int tri) override {
        const auto* ids = indices + tri * 3;
        btVector3 points[3] = {vertices[ids[0]], vertices[ids[1]], vertices[ids[2]]};
        callback->processTriangle(points, part, tri);
    }
};
} // namespace
