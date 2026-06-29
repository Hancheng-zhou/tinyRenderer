// test_pipeline.cpp
// End-to-end test of the MVP -> clip -> screen pipeline.
// Build with CMake (target test_pipeline) or manually:
//   g++ -std=c++17 test_pipeline.cpp ScreenTransform.cpp \
//       -I. -I"E:/VM/CG/lib/eigen-3.4.0" -o test_pipeline.exe

#include <iostream>
#include <iomanip>
#include <cmath>
#include <Eigen/Dense>
#include "Camera.h"
#include "ScreenTransform.h"

namespace {

void print_vec4(const std::string& name, const Eigen::Vector4f& v) {
    std::cout << std::left << std::setw(14) << name
              << "(" << std::setw(10) << v.x()
              << ", " << std::setw(10) << v.y()
              << ", " << std::setw(10) << v.z()
              << ", " << std::setw(10) << v.w() << ")\n";
}

void print_sv(const std::string& name, const ScreenVertex& s) {
    std::cout << "  " << std::left << std::setw(6) << name << "  ";
    print_vec4("clipPos", s.clipPos);
    std::cout << "    " << std::string(10, ' ');
    print_vec4("pos    ", s.pos);
    std::cout << "    depth=" << s.depth << "\n";
}

// Checks |x|<=w, |y|<=w, |z|<=w, w>0 on every vertex.
bool all_inside_frustum(const std::vector<ScreenVertex>& tris) {
    for (const auto& v : tris) {
        const auto& c = v.clipPos;
        if (std::abs(c.x()) > c.w() + 1e-3f) return false;
        if (std::abs(c.y()) > c.w() + 1e-3f) return false;
        if (std::abs(c.z()) > c.w() + 1e-3f) return false;
        if (c.w() <= 0)                     return false;
    }
    return true;
}

void run(const std::string& title,
         const std::vector<Eigen::Vector4f>& verts,
         const std::vector<Eigen::Vector4f>& norms,
         Camera& cam,
         const Eigen::Matrix4f& viewport,
         int expected_clipped_triangles) {
    std::cout << "\n========================================\n";
    std::cout << "Test: " << title << "\n";
    std::cout << "  nverts=" << verts.size() << "  nfaces=" << (verts.size() / 3) << "\n";
    std::cout << "========================================\n";

    // 1) MVP -> ScreenVertex
    auto screen = transformVertices(verts, norms,
                                    Eigen::Matrix4f::Identity(),
                                    cam.get_view_matrix(),
                                    cam.get_projection_matrix(),
                                    viewport);

    // 2) For every face: clip
    std::vector<ScreenVertex> all_clipped;
    for (size_t i = 0; i + 2 < screen.size(); i += 3) {
        auto clipped = clipTrianglesToScreen(
            screen[i], screen[i + 1], screen[i + 2], viewport);
        for (auto& v : clipped) all_clipped.push_back(v);
    }

    int n_out = static_cast<int>(all_clipped.size() / 3);
    std::cout << "  Output triangles: " << n_out
              << "  (expected " << expected_clipped_triangles << ")  "
              << (n_out == expected_clipped_triangles ? "OK" : "FAIL") << "\n";

    // 3) Verify invariant
    bool ok = all_inside_frustum(all_clipped);
    std::cout << "  All output vertices inside [-w,w]^3 and w>0: "
              << (ok ? "OK" : "FAIL") << "\n";

    // 4) Print details
    for (size_t t = 0; t < all_clipped.size(); t += 3) {
        std::cout << "  Triangle " << (t / 3) << ":\n";
        print_sv("v0", all_clipped[t + 0]);
        print_sv("v1", all_clipped[t + 1]);
        print_sv("v2", all_clipped[t + 2]);
    }
}

Camera make_default_camera() {
    Camera cam;
    cam.eye_pos    = Eigen::Vector3f(0, 0, 5);
    cam.target_pos = Eigen::Vector3f(0, 0, 0);
    cam.up_dir     = Eigen::Vector3f(0, 1, 0);
    cam.fov           = 45;
    cam.aspect_ratio  = 1.333f;
    cam.zNear         = 0.1f;
    cam.zFar          = 100.0f;
    return cam;
}

Eigen::Matrix4f make_viewport(int w, int h) {
    Eigen::Matrix4f v = Eigen::Matrix4f::Identity();
    v << w / 2.0f, 0, 0, w / 2.0f,
         0, h / 2.0f, 0, h / 2.0f,
         0, 0, 1, 0,
         0, 0, 0, 1;
    return v;
}

} // namespace

int main() {
    Camera cam = make_default_camera();
    Eigen::Matrix4f viewport = make_viewport(800, 800);

    auto dummy_normal = [](float n) {
        return Eigen::Vector4f(0, n, 0, 0);
    };

    // ----------------------------------------------------------------
    // Test 1: Single small triangle, fully inside the view frustum.
    // Expected: 1 output triangle, identical to input.
    // ----------------------------------------------------------------
    run("1. Small triangle, fully inside",
        {
            Eigen::Vector4f(-0.05f, -0.05f, 0.0f, 1.0f),
            Eigen::Vector4f( 0.05f, -0.05f, 0.0f, 1.0f),
            Eigen::Vector4f( 0.0f,  0.05f, 0.0f, 1.0f),
        },
        { dummy_normal(1), dummy_normal(1), dummy_normal(1) },
        cam, viewport, /*expected=*/1);

    // ----------------------------------------------------------------
    // Test 2: Triangle entirely behind the camera.
    // Expected: 0 output triangles.
    // ----------------------------------------------------------------
    run("2. Triangle behind camera",
        {
            Eigen::Vector4f(0, 0, 10, 1),
            Eigen::Vector4f(1, 0, 10, 1),
            Eigen::Vector4f(0, 1, 10, 1),
        },
        { dummy_normal(1), dummy_normal(1), dummy_normal(1) },
        cam, viewport, /*expected=*/0);

    // ----------------------------------------------------------------
    // Test 3: One vertex far outside on the right.
    // Expected: 1 output triangle (a quad -> 2 triangles in fan split).
    // ----------------------------------------------------------------
    run("3. One vertex far right",
        {
            Eigen::Vector4f( 0.05f, 0.0f, 0.0f, 1.0f),
            Eigen::Vector4f( 5.0f,  0.0f, 0.0f, 1.0f),  // far to the right
            Eigen::Vector4f( 0.0f,  0.05f, 0.0f, 1.0f),
        },
        { dummy_normal(1), dummy_normal(1), dummy_normal(1) },
        cam, viewport, /*expected=*/2);

    // ----------------------------------------------------------------
    // Test 4: One edge entirely outside.
    // Expected: 1 output triangle.
    // ----------------------------------------------------------------
    run("4. One edge outside",
        {
            Eigen::Vector4f( 0.05f, 0.0f, 0.0f, 1.0f),
            Eigen::Vector4f( 5.0f,  0.0f, 0.0f, 1.0f),
            Eigen::Vector4f( 5.0f,  0.05f, 0.0f, 1.0f),
        },
        { dummy_normal(1), dummy_normal(1), dummy_normal(1) },
        cam, viewport, /*expected=*/1);

    // ----------------------------------------------------------------
    // Test 5: Triangle straddling the near plane.
    // Expected: 1 output triangle (a small slice near the camera).
    // ----------------------------------------------------------------
    run("5. Triangle straddling near plane",
        {
            Eigen::Vector4f(0.0f,  0.0f,  -0.05f, 1.0f),  // very close
            Eigen::Vector4f(0.5f,  0.0f,  -0.5f,  1.0f),
            Eigen::Vector4f(0.0f,  0.5f,  -0.5f,  1.0f),
        },
        { dummy_normal(1), dummy_normal(1), dummy_normal(1) },
        cam, viewport, /*expected=*/1);

    // ----------------------------------------------------------------
    // Test 6: Two disjoint triangles, both inside.
    // Expected: 2 output triangles.
    // ----------------------------------------------------------------
    run("6. Two disjoint triangles, both inside",
        {
            Eigen::Vector4f(-0.05f, -0.05f, 0.0f, 1.0f),
            Eigen::Vector4f( 0.0f,  -0.05f, 0.0f, 1.0f),
            Eigen::Vector4f(-0.025f, 0.0f,  0.0f, 1.0f),

            Eigen::Vector4f( 0.05f,  0.05f, 0.0f, 1.0f),
            Eigen::Vector4f( 0.0f,   0.05f, 0.0f, 1.0f),
            Eigen::Vector4f( 0.025f, 0.0f,  0.0f, 1.0f),
        },
        { dummy_normal(1), dummy_normal(1), dummy_normal(1),
          dummy_normal(1), dummy_normal(1), dummy_normal(1) },
        cam, viewport, /*expected=*/2);

    // ----------------------------------------------------------------
    // Test 7: Mix: one inside, one outside.
    // Expected: 1 output triangle.
    // ----------------------------------------------------------------
    run("7. Mix: one inside, one behind camera",
        {
            Eigen::Vector4f(-0.05f, -0.05f, 0.0f, 1.0f),  // inside
            Eigen::Vector4f( 0.05f, -0.05f, 0.0f, 1.0f),
            Eigen::Vector4f( 0.0f,   0.05f, 0.0f, 1.0f),

            Eigen::Vector4f(0, 0, 10, 1),                   // behind
            Eigen::Vector4f(1, 0, 10, 1),
            Eigen::Vector4f(0, 1, 10, 1),
        },
        { dummy_normal(1), dummy_normal(1), dummy_normal(1),
          dummy_normal(1), dummy_normal(1), dummy_normal(1) },
        cam, viewport, /*expected=*/1);

    // ----------------------------------------------------------------
    // Test 8: Invariant -- w must be > 0 after normalizeClipW.
    // ----------------------------------------------------------------
    {
        std::cout << "\n========================================\n";
        std::cout << "Test: 8. w>0 invariant check\n";
        std::cout << "========================================\n";
        std::vector<Eigen::Vector4f> v = {
            Eigen::Vector4f(0, 0, -0.1f, 1),   // near center
            Eigen::Vector4f(0, 0, -50,   1),   // mid
            Eigen::Vector4f(0, 0, -100,  1),   // far
        };
        std::vector<Eigen::Vector4f> n = {
            dummy_normal(1), dummy_normal(1), dummy_normal(1),
        };
        auto screen = transformVertices(v, n,
                                        Eigen::Matrix4f::Identity(),
                                        cam.get_view_matrix(),
                                        cam.get_projection_matrix(),
                                        viewport);
        bool all_pos = true;
        for (size_t i = 0; i < screen.size(); ++i) {
            float w = screen[i].clipPos.w();
            std::cout << "  vert " << i << "  w=" << w
                      << (w > 0 ? " OK" : " NEGATIVE!") << "\n";
            if (w <= 0) all_pos = false;
        }
        std::cout << "  All w>0: " << (all_pos ? "OK" : "FAIL") << "\n";
    }

    std::cout << "\nAll tests done.\n";
    return 0;
}
