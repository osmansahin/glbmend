// Indexed triangle mesh and topology statistics.
#pragma once
#include "math.hpp"
#include <array>
#include <string>
#include <vector>

namespace mk {

struct Mesh {
    std::vector<V3> pos, nrm, col; // col is linear RGB
    std::vector<V2> uv;            // glTF convention: v grows downwards
    std::vector<V4> tan;
    std::vector<uint32_t> idx;
    size_t vertexCount() const { return pos.size(); }
    size_t triangleCount() const { return idx.size() / 3; }
};

struct Bounds {
    V3 lo{1e30f, 1e30f, 1e30f}, hi{-1e30f, -1e30f, -1e30f};
    void add(V3 p) { lo = vmin(lo, p); hi = vmax(hi, p); }
    V3 center() const { return (lo + hi) * 0.5f; }
    V3 size() const { return hi - lo; }
};
Bounds boundsOf(const Mesh& m);

struct Topology {
    size_t vertices = 0, triangles = 0, components = 0;
    size_t boundaryEdges = 0, nonManifoldEdges = 0, misorientedEdges = 0, nonManifoldVertices = 0, degenerateTriangles = 0;
    double volume = 0, area = 0;
    long long euler = 0;
    bool watertight() const { return triangles > 0 && boundaryEdges == 0 && nonManifoldEdges == 0 && misorientedEdges == 0; }
    // Watertight, and no two parts touch in a single point. (Parts that pass through each other are not looked for.)
    bool closedManifold() const { return watertight() && nonManifoldVertices == 0; }
    std::string explain() const;
};
Topology analyzeTopology(const Mesh& m);
// Separates surfaces that touch only in one vertex: every part but the largest gets its own copy, moved
// a little into that part. Returns the number of such vertices; when there are any, vertices with equal
// positions become one, and only positions, normals and colours are kept.
size_t splitPinchedVertices(Mesh& m);

// Merge vertices with identical positions (attributes of the first occurrence are kept).
// `newIndex` (optional) receives the merged index of every vertex.
Mesh weldPositions(const Mesh& m, std::vector<uint32_t>* newIndex = nullptr);
// Removes triangles with NaN, infinite or absurdly large coordinates; returns how many.
size_t dropNonFinite(Mesh& m);
// Component id for every triangle; returns the component count.
int triangleComponents(const Mesh& m, std::vector<int>& comp);
void computeNormals(Mesh& m, bool weakSlivers = false); // angle weighted; slivers count less if asked, as the repair needs it
// One normal per triangle corner, averaged only over triangles that meet at less than `degrees`.
std::vector<V3> cornerNormals(const Mesh& m, double degrees);
// The same as vertex normals: a vertex on a sharp edge becomes one vertex per side. Positions stay equal.
void splitHardEdges(Mesh& m, double degrees);
std::vector<std::vector<uint32_t>> vertexNeighbors(const Mesh& m);
// Compressed vertex adjacency (CSR).
struct Adjacency {
    std::vector<uint32_t> start, nbr;
};
Adjacency buildAdjacency(const Mesh& m);
// Same, but vertices that share a position (UV seams, flat shading) are neighbours of each other
// and of each other's neighbours.
Adjacency weldedAdjacency(const Mesh& m);
void compact(Mesh& m); // drop unreferenced vertices

} // namespace mk
