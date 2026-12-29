#ifndef PHYSICS_SMALL_VECTOR_H
#define PHYSICS_SMALL_VECTOR_H

#include <cstddef>
#include <vector>

namespace PhysicsEngine {
namespace Detail {

// Inline storage for the usual small outlines; larger ones spill to the heap.
// Narrow phase runs per candidate pair per step, so small polygons must not
// allocate.
constexpr std::size_t kInlineVertices = 8;
template <class T, std::size_t N = kInlineVertices>
class SmallVector {
public:
    void push_back(const T& value) {
        if (count < N) {
            local[count] = value;
        } else {
            if (count == N) heap.assign(local, local + N);
            heap.push_back(value);
        }
        ++count;
    }
    bool empty() const { return count == 0; }
    std::size_t size() const { return count; }
    const T* data() const { return count <= N ? local : heap.data(); }
    const T* begin() const { return data(); }
    const T* end() const { return data() + count; }
    const T& back() const { return data()[count - 1]; }
    const T& operator[](std::size_t i) const { return data()[i]; }

private:
    T local[N];
    std::vector<T> heap;
    std::size_t count = 0;
};

// Whether hypot(x, y) is certainly more than best, without computing it. The
// loops that look for the closest feature ask this of each candidate first.
inline bool FartherThan(double best, double x, double y) {
    return x * x + y * y > (1 + 1e-9) * (best * best);
}

} // namespace Detail
} // namespace PhysicsEngine

#endif // PHYSICS_SMALL_VECTOR_H
