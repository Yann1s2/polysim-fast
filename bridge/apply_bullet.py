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
           '''if (!m_useQuantization && m_curNodeIndex > 0 &&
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


def apply(root):
    root = Path(root).resolve(strict=True)
    for rel, modify in [(REL, traversal), (GJK, support)]:
        source = root / rel
        if not (root / 'CMakeFiles').is_dir() or source.resolve(strict=True) != source:
            raise ValueError('Expected a CMake build with a local generated Bullet copy')
        before = source.read_text()
        after = modify(before)
        if before != after:
            source.write_text(after)


if __name__ == '__main__':
    if len(sys.argv) != 2:
        raise SystemExit(__doc__)
    apply(sys.argv[1])
