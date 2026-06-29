// test_clip.cpp
// Standalone test for the MVP -> clip pipeline.
// Compile and link with ScreenTransform.cpp / ScreenTransform.h / Camera.h.
//
// Build (PowerShell, Windows):
//   g++ -std=c++17 -O0 -g test_clip.cpp ScreenTransform.cpp -I. -o test_clip.exe
//   (or use the project's CMake to add test_clip.cpp)

#include <iostream>
#include <iomanip>
#include <cmath>
#include <Eigen/Dense>
#include "Camera.h"
#include "ScreenTransform.h"

static void print_vec4(const std::string& name, const Eigen::Vector4f& v) {
    std::cout << std::left << std::setw(20) << name
              << "(" << std::setw(10) << v.x()
              << ", " << std::setw(10) << v.y()
              << ", " << std::setw(10) << v.z()
              << ", " << std::setw(10) << v.w() << ")\n";
}

static void print_sv(const std::string& name, const ScreenVertex& s) {
    std::cout << std::left << std::setw(12) << name << "  ";
    print_vec4("clipPos", s.clipPos);
    std::cout << std::string(28, ' ');
    print_vec4("pos    ", s.pos);
    std::cout << "  depth = " << s.depth << "\n";
}

static void run_case(const std::string& title,
                     Eigen::Vector4f v0, Eigen::Vector4f v1, Eigen::Vector4f v2,
                     Camera& cam) {
    std::cout << "\n========================================\n";
    std::cout << "Case: " << title << "\n";
    std::cout << "========================================\n";

    // Build a 1-vertex list for each input and run transformVertices.
    std::vector<Eigen::Vector4f> verts = { v0, v1, v2 };
    std::vector<Eigen::Vector4f> norms = {
        Eigen::Vector4f(0, 1, 0, 0),
        Eigen::Vector4f(0, 1, 0, 0),
        Eigen::Vector4f(0, 1, 0, 0),
    };

    Eigen::Matrix4f model = Eigen::Matrix4f::Identity();
    Eigen::Matrix4f view = cam.get_view_matrix();
    Eigen::Matrix4f proj = cam.get_projection_matrix();

    // Simple viewport (identity-like; we only check clipPos here).
    Eigen::Matrix4f viewport = Eigen::Matrix4f::Identity();

    auto screen = transformVertices(verts, norms, model, view, proj, viewport);

    std::cout << "--- After transformVertices (clip space) ---\n";
    print_sv("v0", screen[0]);
    print_sv("v1", screen[1]);
    print_sv("v2", screen[2]);

    // Sanity: w should be > 0 after normalize (if normalizeClipW is enabled).
    for (int i = 0; i < 3; ++i) {
        std::cout << "  w[" << i << "] = " << screen[i].clipPos.w()
                  << (screen[i].clipPos.w() < 0 ? "  (NEGATIVE!)" : "") << "\n";
    }

    // Now run clipTrianglesToScreen.
    std::cout << "--- After clipTrianglesToScreen ---\n";
    auto clipped = clipTrianglesToScreen(screen[0], screen[1], screen[2], viewport);

    std::cout << "  Number of output triangles: "
              << (clipped.size() / 3) << "  ("
              << clipped.size() << " ScreenVertex entries)\n";

    for (size_t t = 0; t < clipped.size(); t += 3) {
        std::cout << "  Triangle " << (t / 3) << ":\n";
        print_sv("    v0", clipped[t + 0]);
        print_sv("    v1", clipped[t + 1]);
        print_sv("    v2", clipped[t + 2]);

        // Verify: every vertex must satisfy |x| <= w, |y| <= w, |z| <= w.
        for (int k = 0; k < 3; ++k) {
            const auto& c = clipped[t + k].clipPos;
            bool ok = (std::abs(c.x()) <= c.w() + 1e-4f) &&
                      (std::abs(c.y()) <= c.w() + 1e-4f) &&
                      (std::abs(c.z()) <= c.w() + 1e-4f) &&
                      (c.w() > 0);
            std::cout << "      vert " << k
                      << (ok ? "  INSIDE [-w,w]^3" : "  OUT OF BOUNDS!") << "\n";
        }
    }
}

int main() {
    // Camera matches the project's default in Camera.h:
    //   eye=(0,0,5), target=(0,0,0), up=(0,1,0)
    //   fov=45, aspect=1.333, near=0.1, far=100
    Camera cam;
    cam.eye_pos    = Eigen::Vector3f(0, 0, 5);
    cam.target_pos = Eigen::Vector3f(0, 0, 0);
    cam.up_dir     = Eigen::Vector3f(0, 1, 0);
    cam.fov           = 45;
    cam.aspect_ratio  = 1.333f;
    cam.zNear         = 0.1f;
    cam.zFar          = 100.0f;

    // ============================================================
    // Case 1: Triangle completely inside the view frustum.
    // All 3 vertices should be in [-w, w]^3 -> 1 triangle out.
    // ============================================================
    run_case("1. Triangle fully inside (small, near origin)",
             Eigen::Vector4f(-0.05f, -0.05f, 0.0f, 1.0f),
             Eigen::Vector4f( 0.05f, -0.05f, 0.0f, 1.0f),
             Eigen::Vector4f( 0.0f,  0.05f, 0.0f, 1.0f),
             cam);

    // ============================================================
    // Case 2: Triangle completely outside (behind camera, z > eye).
    // All 3 vertices out of [-w, w]^3 -> 0 triangles out.
    // ============================================================
    run_case("2. Triangle fully outside (behind camera)",
             Eigen::Vector4f(0.0f, 0.0f, 10.0f, 1.0f),
             Eigen::Vector4f(1.0f, 0.0f, 10.0f, 1.0f),
             Eigen::Vector4f(0.0f, 1.0f, 10.0f, 1.0f),
             cam);

    // ============================================================
    // Case 3: 1 vertex outside on the right (x too large).
    // Expect 1 triangle after clipping.
    // ============================================================
    run_case("3. 1 vertex outside (right edge)",
             Eigen::Vector4f( 0.05f, 0.0f, 0.0f, 1.0f),
             Eigen::Vector4f( 5.0f,  0.0f, 0.0f, 1.0f),  // far to the right
             Eigen::Vector4f( 0.0f,  0.05f, 0.0f, 1.0f),
             cam);

    // ============================================================
    // Case 4: 2 vertices outside (one edge entirely outside).
    // Expect 1 triangle after clipping.
    // ============================================================
    run_case("4. 1 edge outside (two vertices way out)",
             Eigen::Vector4f( 0.05f, 0.0f, 0.0f, 1.0f),
             Eigen::Vector4f( 5.0f,  0.0f, 0.0f, 1.0f),
             Eigen::Vector4f( 5.0f,  0.05f, 0.0f, 1.0f),
             cam);

    // ============================================================
    // Case 5: Triangle straddling the near plane.
    // Some vertices are very close to the camera (z_cam ~= -n),
    // some are far. Expect clipping on the z <= w plane.
    // ============================================================
    run_case("5. Triangle straddling near plane",
             Eigen::Vector4f( 0.0f,  0.0f,  0.0f, 1.0f),
             Eigen::Vector4f( 0.5f,  0.0f,  0.0f, 1.0f),
             Eigen::Vector4f( 0.0f,  0.5f,  0.0f, 1.0f),
             cam);

    // ============================================================
    // Case 6: Triangle straddling multiple planes (corner cut).
    // Vertices in all 4 (+x, -x, +y, -y) directions.
    // Expect a clipped polygon -> multiple triangles out.
    // ============================================================
    run_case("6. Triangle straddling multiple planes",
             Eigen::Vector4f(-2.0f, -2.0f, 0.0f, 1.0f),
             Eigen::Vector4f( 2.0f, -2.0f, 0.0f, 1.0f),
             Eigen::Vector4f( 0.0f,  2.0f, 0.0f, 1.0f),
             cam);

    std::cout << "\nAll cases done.\n";
    return 0;
}
