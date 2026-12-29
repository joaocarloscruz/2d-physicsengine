#ifndef PHYSICS_SHAPE_CAST_H
#define PHYSICS_SHAPE_CAST_H

#include "physics/core/shape.h"
#include <typeinfo>

namespace PhysicsEngine {
namespace Detail {

// dynamic_cast, skipping the walk for a shape of exactly that type.
template <class T>
const T* As(const Shape* shape) {
    return shape && typeid(*shape) == typeid(T) ? static_cast<const T*>(shape) : dynamic_cast<const T*>(shape);
}

} // namespace Detail
} // namespace PhysicsEngine

#endif // PHYSICS_SHAPE_CAST_H
