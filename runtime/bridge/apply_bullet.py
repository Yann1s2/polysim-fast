"""Specialize only the generated Bullet copy during CMake configuration."""
from pathlib import Path
import re
import sys

MARK = '// PT_STATIC_RAY_CACHE v1'
REL = Path('bullet-src/BulletCollision/BroadphaseCollision/btQuantizedBvh.cpp')


def traversal(text):
    if MARK in text:
        return text
    # One diagnostic high-water mark in this Bullet version is global. No
    # other units reference it. Thread-local storage avoids a shared data race.
    text, hits = re.subn(r'(?m)^int\s+maxIterations\s*=\s*0;', '', text)
    if hits != 1:
        raise ValueError('Unexpected iteration counter in btQuantizedBvh.cpp')
    code = Path(__file__).with_name('cache.inl').read_text()
    anchor = '#define RAYAABB2'
    if text.count(anchor) != 1:
        raise ValueError('Unexpected ray solver in btQuantizedBvh.cpp')
    text = text.replace(anchor, anchor + '\n' + MARK + '\n' +
                        'static thread_local int maxIterations = 0;\n' + code)

    def insert(name, body, count=1):
        nonlocal text
        sig = r'\bbtQuantizedBvh::' + name + r'\s*\([^{};]*\)[^{};]*\{'
        text, n = re.subn(sig, lambda m: m.group() + '\n\t' + body, text)
        if n != count:
            raise ValueError(f'Unexpected number of {name} definitions ({n})')
    # Trees are immutable during traversal. This Bullet version only refits
    # quantized trees. The native simulator creates static unquantized trees.
    # Bust thread caches on lifetime changes, rebuilds and all deserializers.
    insert('btQuantizedBvh', 'invalidateQueryPaths();', 2)
    insert('~btQuantizedBvh', 'invalidateQueryPaths();')
    insert('buildTree', 'if (!m_curNodeIndex) invalidateQueryPaths();')
    for suffix in ['Float', 'Double', 'InPlace']:
        insert('deSerialize' + suffix, 'invalidateQueryPaths();')
    # Cache only full-tree AABB queries and zero-extent rays. Box casts,
    # subtree traversals and all quantized paths stay on the original code.
    insert('reportRayOverlappingNodex',
           '''lastRay = nullptr;
    if (!m_useQuantization && m_curNodeIndex > 0 &&
        cachedQuery<true>(&m_contiguousNodes[0], m_curNodeIndex, nodeCallback, raySource, rayTarget))
        return;''')
    insert('reportAabbOverlappingNodex',
           '''if (!m_useQuantization && m_curNodeIndex > 0 &&
        cachedQuery<false>(&m_contiguousNodes[0], m_curNodeIndex, nodeCallback, aabbMin, aabbMax))
        return;''')
    return text


GJK = Path('bullet-src/BulletCollision/NarrowPhaseCollision/btGjkPairDetector.cpp')


def support(text):
    if 'polysimHull' in text:
        return text
    anchor = '#include "btGjkPairDetector.h"'
    if text.count(anchor) != 1:
        raise ValueError('Unexpected GJK source')
    code = Path(__file__).with_name('support.inl').read_text()
    text = text.replace(anchor, anchor + '\n' + code)
    for side, fn in [('A', 'polysimHull'), ('B', 'polysimTriangle')]:
        shape = f'm_minkowski{side}'
        axis = f'seperatingAxisIn{side}'
        old = f'{shape}->localGetSupportVertexWithoutMarginNonVirtual({axis})'
        if old not in text:
            raise ValueError('Unexpected GJK support mapping')
        text = text.replace(old, f'{fn}({shape}, {axis})', 1)
    return text


INLINE_TAG = '// PolySim: inline the short simplex steps under ThinLTO.'


def simplex(text):
    if INLINE_TAG in text:
        return text
    # Alter optimization hints only. ThinLTO otherwise leaves several calls
    # in the inner loop after the support function changes. Keep the large
    # tetrahedron solver out of line; other toolchains retain their defaults.
    anchor = '#include "btVoronoiSimplexSolver.h"'
    if text.count(anchor) != 1:
        raise ValueError('Unexpected simplex source')
    text = text.replace(anchor, anchor + '\n' + INLINE_TAG + '''
#if defined(__clang__) && defined(__aarch64__)
#define PS_GJK_INLINE __attribute__((always_inline))
#else
#define PS_GJK_INLINE
#endif''')
    for name in ['inSimplex', 'addVertex', 'updateClosestVectorAndPoints',
                 'closest', 'reduceVertices', 'compute_points', 'closestPtPointTriangle']:
        definition = r'(?m)^(bool|void)\s+btVoronoiSimplexSolver::' + name + r'\s*\('
        text, count = re.subn(definition, r'PS_GJK_INLINE \g<0>', text)
        if count != 1:
            raise ValueError(f'Unexpected simplex method {name}')
    return text


def inline(name):
    return Path(__file__).with_name(name + '.inl').read_text()


def once(text, old, new):
    if text.count(old) != 1:
        raise ValueError(f'Unexpected Bullet source around {old!r}')
    return text.replace(old, new)


def mesh(text):
    if 'struct DirectMeshNodes' in text:
        return text
    header = '#include "LinearMath/btSerializer.h"'
    text = once(text, header, header + '\n' + inline('mesh'))
    for method, query in [
        ('performRaycast', 'reportRayOverlappingNodex(&direct, raySource, rayTarget)'),
        ('processAllTriangles', 'reportAabbOverlappingNodex(&direct, aabbMin, aabbMax)'),
    ]:
        start = text.index('{', text.index('btBvhTriangleMeshShape::' + method)) + 1
        text = text[:start] + '''
    DirectMeshNodes direct(callback);
    if (direct.bind(m_meshInterface)) {
        m_bvh->''' + query + ''';
        return;
    }
''' + text[start:]
    return text


def probe(text):
    if 'class CarProbe final' in text:
        return text
    header = '#include "BulletCollision/CollisionDispatch/btCollisionObjectWrapper.h"'
    text = once(text, header, header + '\n' + inline('probe'))
    return once(text, 'concaveShape->processAllTriangles( &m_btConvexTriangleCallback,', '''
#ifdef PS_CAR_PROBE
            CarProbe probe(m_btConvexTriangleCallback, convexBodyWrap, triBodyWrap, collisionMarginTriangle);
            btTriangleCallback* visitor = probe.callback();
#else
            btTriangleCallback* visitor = &m_btConvexTriangleCallback;
#endif
            concaveShape->processAllTriangles(visitor,''')


def audit(text):
    if 'psCheckingSeparation' in text:
        return text
    pos = text.index('{', text.index('void btManifoldResult::addContactPoint(')) + 1
    guard = '''#if defined(POLYSIM_AUDIT) && defined(__aarch64__) && defined(__ARM_NEON) && !defined(BT_USE_DOUBLE_PRECISION) && !defined(BT_USE_NEON) && !defined(__FAST_MATH__)
#include <cstdlib>
extern thread_local bool psCheckingSeparation;
#define PS_CHECK_CONTACT
#endif
'''
    return guard + text[:pos] + '''
#ifdef PS_CHECK_CONTACT
    if (psCheckingSeparation) std::abort();
#endif
''' + text[pos:]


def dynamics(text):
    if '// PolySim: no collision sweep' in text:
        return text
    start = text.index('btDiscreteDynamicsWorld::createPredictiveContacts(')
    pos = text.index('body->predictIntegratedTransform(timeStep, predictedTrans);', start)
    # The normal prediction is still needed for the car's swept AABB.
    text = text[:pos] + '''// PolySim: no collision sweep with CCD disabled.
            if (!getDispatchInfo().m_useContinuous || !body->getCcdSquareMotionThreshold()) continue;
            ''' + text[pos:]
    anchor = 'BT_PROFILE("solveConstraints");'
    return once(text, anchor, anchor + '\n' + inline('free_body'))


def damping(text):
    if 'static thread_local Factors' in text:
        return text
    pattern = (r'm_linearVelocity \*= btPow\(btScalar\(1\)-m_linearDamping, timeStep\);\s*'
               r'm_angularVelocity \*= btPow\(btScalar\(1\)-m_angularDamping, timeStep\);')
    result, hits = re.subn(pattern, lambda _: inline('damping'), text)
    if hits != 1:
        raise ValueError('Unexpected damping expression')
    return result


def access(text):
    friend = 'friend class btRaycastVehicle;'
    if friend in text:
        return text
    anchor = 'class btDefaultVehicleRaycaster : public btVehicleRaycaster\n{'
    return once(text, anchor, anchor + '\n    ' + friend)


def wheels(text):
    if 'struct WheelBasis' in text:
        return text
    for anchor in ['#define ROLLING_INFLUENCE_FIX', 'static btRigidBody s_fixed(0, 0,0);',
                   'm_groundObject = &getFixedBody();', 'updateWheelTransformsWS( wheel,false);',
                   'btScalar sideFrictionStiffness2 = btScalar(1.0);']:
        if text.count(anchor) != 1:
            raise ValueError(f'Unexpected vehicle source around {anchor!r}')
    # The zero-mass proxy is never modified by the headless tire solver.
    init = 's_fixed.setMassProps(btScalar(0.),btVector3(btScalar(0.),btScalar(0.),btScalar(0.)));'
    text = once(text, init, '')
    # Feed packet hits through this exact version of Bullet's suspension code.
    pos = text.index('btScalar btRaycastVehicle::rayCast')
    start = text.index('wheel.m_raycastInfo.m_groundObject = 0;', pos)
    end = text.index('return depth;', start)
    fast = once(inline('vehicle'), '/*PS_RESOLVE_RAY*/', text[start:end].rstrip())
    anchor = 'void btRaycastVehicle::updateVehicle( btScalar step )'
    helpers = inline('wheel_rays') + '\nextern btScalar sideFrictionStiffness2;\n' + inline('tires')
    text = once(text, anchor, helpers + '\n' + anchor)
    pos = text.index('{', text.index(anchor)) + 1
    return text[:pos] + '\n' + fast + text[pos:]


def apply(root):
    root = Path(root).resolve(strict=True)
    bullet = root / 'bullet-src'
    if not (root / 'CMakeFiles').is_dir() or 'polytrack: no SIMD' not in (bullet / 'LinearMath/btScalar.h').read_text():
        raise ValueError('Expected a CMake build with a local generated Bullet copy')
    files = {
        root / REL: traversal,
        root / GJK: support,
        root / GJK.with_name('btVoronoiSimplexSolver.cpp'): simplex,
        bullet / 'BulletCollision/CollisionShapes/btBvhTriangleMeshShape.cpp': mesh,
        bullet / 'BulletCollision/CollisionDispatch/btConvexConcaveCollisionAlgorithm.cpp': probe,
        bullet / 'BulletCollision/CollisionDispatch/btManifoldResult.cpp': audit,
        bullet / 'BulletDynamics/Vehicle/btRaycastVehicle.h': access,
        bullet / 'BulletDynamics/Vehicle/btRaycastVehicle.cpp': wheels,
        bullet / 'BulletDynamics/Dynamics/btDiscreteDynamicsWorld.cpp': dynamics,
        bullet / 'BulletDynamics/Dynamics/btRigidBody.cpp': damping,
    }
    changes = {}
    for source, modify in files.items():
        if source.resolve(strict=True) != source:
            raise ValueError(f'Not a generated source file: {source}')
        before = source.read_text()
        after = modify(before)
        if before != after:
            changes[source] = after
    for path, text in changes.items():
        path.write_text(text)


if __name__ == '__main__':
    if len(sys.argv) != 2:
        raise SystemExit(__doc__)
    apply(sys.argv[1])
