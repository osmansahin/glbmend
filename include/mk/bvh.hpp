// Bounding volume hierarchy over triangles: closest point and ray queries.
#pragma once
#include "mesh.hpp"

namespace mk {

struct ClosestHit {
    int tri = -1;
    float dist2 = 1e30f;
    float u = 0, v = 0; // weights of vertices 1 and 2
    V3 point;
};
struct RayHit {
    int tri = -1;
    float t = 1e30f;
    float u = 0, v = 0;
};

V3 closestPointOnTriangle(V3 p, V3 a, V3 b, V3 c, float& u, float& v);

class Bvh {
public:
    Bvh() = default;
    explicit Bvh(const Mesh& m) { build(m); }
    void build(const Mesh& m);
    ClosestHit closest(V3 p, float maxDist = 1e15f) const;
    RayHit raycast(V3 o, V3 d, float tmin = 0, float tmax = 1e30f) const;
    bool occluded(V3 o, V3 d, float tmin, float tmax) const;
    bool empty() const { return tris_.empty(); }
    // Levels of the tree. The traversal stacks have a fixed size, so `build` keeps every tree below the limit.
    static constexpr int kMaxDepth = 80;
    int depth() const { return depth_; }

private:
    struct Node {
        V3 lo;
        uint32_t a = 0; // leaf: first triangle; inner: index of the right child
        V3 hi;
        uint32_t n = 0; // leaf: triangle count; inner: 0
    };
    struct Tri {
        V3 a, e1, e2;
        int id;
    };
    std::vector<Node> nodes_;
    std::vector<Tri> tris_;
    int depth_ = 0;
};

} // namespace mk
