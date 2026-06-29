#include "ScreenTransform.h"

namespace {




// Normalize a clip-space point so that w >= 0.
    // Required because some projection conventions can produce w < 0
    // for points behind the camera; Sutherland-Hodgman and perspective
    // divide both assume w > 0.
    inline void normalizeClipW(Eigen::Vector4f& p) {
        if (p.w() < 0.0f) {
            p = -p;
        }
    }


// Transform a clip-space point to screen space (perspective divide + viewport).
// NDC z is stored in depth, range [-1, 1] (GAMES101 convention).
inline Eigen::Vector4f toScreen(const Eigen::Vector4f& clip,
                                 const Eigen::Matrix4f& viewport) {
    float w = clip.w();
    // Defensive: if w is near zero, return a degenerate point.
    // The caller is expected to have culled such vertices already.
    if (std::abs(w) < 1e-8f) {
        return Eigen::Vector4f(0, 0, 0, 1);
    }
    Eigen::Vector4f ndc(clip.x() / w, clip.y() / w, clip.z() / w, 1.0f);
    return viewport * ndc;
}

// Sutherland-Hodgman polygon clipping against a convex polyhedron
// (here: the 6 planes of the view frustum).
// Plane:  p . (x, y, z, w) <= 0  means the point is kept.
// We apply the 6 planes: |x|<=w, |y|<=w, |z|<=w.

struct Plane { int axis; float sign; };
// axis: 0=x, 1=y, 2=z
// sign: +1 means upper bound (component <= w), -1 means lower bound (-component <= w)

// Classify a point against a plane.
// Inside condition: sign * pos[axis] <= pos.w()
// Returns: -1 outside, 0 on the plane, +1 inside.
inline int classify(const Eigen::Vector4f& p, int axis, float sign) {
    float v = sign * p[axis];
    float w = p.w();
    if (v < w) return 1;        // inside
    if (v == w) return 0;       // on the plane
    return -1;                  // outside
}

// Compute the intersection of edge p0->p1 with the plane (linear interpolation).
inline Eigen::Vector4f intersect(const Eigen::Vector4f& p0,
                                  const Eigen::Vector4f& p1,
                                  int axis, float sign) {
    // Solve: sign * (p0 + t*(p1-p0))[axis] = (p0 + t*(p1-p0)).w()
    //   sign * (p0_a + t*(p1_a - p0_a)) = p0_w + t*(p1_w - p0_w)
    //   sign * p0_a - p0_w = t * (p1_w - p0_w - sign * (p1_a - p0_a))
    float num   = sign * p0[axis] - p0.w();
    float denom = (p1.w() - p0.w()) - sign * (p1[axis] - p0[axis]);
    if (std::abs(denom) < 1e-12f) return p0;
    float t = num / denom;
    return p0 + t * (p1 - p0);
}

// Clip a closed polyline (head-to-tail) against a single plane; returns the new list.
std::vector<Eigen::Vector4f> clipAgainstPlane(std::vector<Eigen::Vector4f> verts,
                                                int axis, float sign) {
    if (verts.empty()) return verts;
    std::vector<Eigen::Vector4f> out;
    out.reserve(verts.size() + 1);
    size_t n = verts.size();
    for (size_t i = 0; i < n; ++i) {
        const Eigen::Vector4f& A = verts[i];
        const Eigen::Vector4f& B = verts[(i + 1) % n];
        int aIn = classify(A, axis, sign);
        int bIn = classify(B, axis, sign);
        bool Ainside = (aIn >= 0);
        bool Binside = (bIn >= 0);
        if (Ainside) out.push_back(A);
        if (Ainside != Binside) {
            out.push_back(intersect(A, B, axis, sign));
        }
    }
    return out;
}

// Input: 3 ScreenVertex entries (in clip space).
// Output: 0 / 3 / 6 / 9 ... ScreenVertex entries (in screen space).
// Each group of 3 forms a triangle; caller iterates with step 3.
std::vector<ScreenVertex> clipTriangle(
    const ScreenVertex& v0, const ScreenVertex& v1, const ScreenVertex& v2,
    const Eigen::Matrix4f& viewport)
{
    // Collect the 3 vertices' clip-space coordinates.
    std::vector<Eigen::Vector4f> poly = { v0.clipPos, v1.clipPos, v2.clipPos };
    for (auto& p : poly) normalizeClipW(p);
    // 6 planes: x <= w, x >= -w  (i.e. -x <= w),
    //           y <= w, y >= -w, z <= w, z >= -w.
    // sign=+1 means p[axis] <= w; sign=-1 means -p[axis] <= w.
    const Plane planes[6] = {
        {0, +1.0f}, {0, -1.0f},
        {1, +1.0f}, {1, -1.0f},
        {2, +1.0f}, {2, -1.0f},
    };
    for (const auto& pl : planes) {
        poly = clipAgainstPlane(std::move(poly), pl.axis, pl.sign);
        if (poly.size() < 3) return {};   // completely outside
    }

    // Fan-triangulate the resulting polygon.
    std::vector<ScreenVertex> out;
    out.reserve(poly.size() - 2);
    for (size_t i = 1; i + 1 < poly.size(); ++i) {
        ScreenVertex a, b, c;
        a.clipPos = poly[0];
        b.clipPos = poly[i];
        c.clipPos = poly[i + 1];

        // NOTE: vertex attributes (color/normal/uv) need perspective-correct
        // interpolation using 1/w. For now, we use affine interpolation in
        // screen space as a placeholder; will be upgraded later.
        a.pos = toScreen(a.clipPos, viewport);
        b.pos = toScreen(b.clipPos, viewport);
        c.pos = toScreen(c.clipPos, viewport);

        a.depth = a.clipPos.z() / a.clipPos.w();
        b.depth = b.clipPos.z() / b.clipPos.w();
        c.depth = c.clipPos.z() / c.clipPos.w();

        // Placeholder: use v0's worldPos/normal for all three.
        a.worldPos = v0.worldPos;
        b.worldPos = v0.worldPos;
        c.worldPos = v0.worldPos;
        a.normal = v0.normal;
        b.normal = v0.normal;
        c.normal = v0.normal;

        out.push_back(std::move(a));
        out.push_back(std::move(b));
        out.push_back(std::move(c));
    }
    return out;
}

} // namespace


// Public triangle-clipping entry point.
// Returns 0 / N ScreenVertex entries (every 3 form a triangle).
std::vector<ScreenVertex> clipTrianglesToScreen(
    const ScreenVertex& v0, const ScreenVertex& v1, const ScreenVertex& v2,
    const Eigen::Matrix4f& viewport)
    {
        return clipTriangle(v0, v1, v2, viewport);
    }

std::vector<ScreenVertex> transformVertices(
        const std::vector<Eigen::Vector4f>& vertices,
        const std::vector<Eigen::Vector4f>& norms,
        const Eigen::Matrix4f& model,
        const Eigen::Matrix4f& view,
        const Eigen::Matrix4f& projection,
        const Eigen::Matrix4f& viewport
    ) {
        std::vector<ScreenVertex> result;
        result.reserve(vertices.size());
        
        // Precompute the normal matrix: inverse-transpose of the model's 3x3 block.
        Eigen::Matrix3f normalMatrix = model.block<3, 3>(0, 0).inverse().transpose();
        
        for (size_t i = 0; i < vertices.size(); ++i) {
            ScreenVertex sr;
            Eigen::Vector4f localPos(vertices[i].x(), vertices[i].y(), vertices[i].z(), 1.0f);
            Eigen::Vector4f worldPos = model * localPos;
            Eigen::Vector4f viewPos = view * worldPos;
            Eigen::Vector4f clipPos = projection * viewPos;
            normalizeClipW(clipPos);
            // Keep clip-space coordinates (used by the rasterizer for perspective-correct interpolation).
            sr.clipPos = clipPos;

            sr.worldPos = worldPos.head<3>();
            sr.normal = (normalMatrix * norms[i].head<3>()).normalized();
            result.push_back(sr);
        }
        return result;
    }