#include <iostream>
#include <Eigen/Dense>
#include "Camera.h"

void Test_view_matrix() {
    Camera camera;

    Eigen::Matrix4f view = camera.get_view_matrix();

    std::cout << "===== View Matrix Tests =====" << std::endl;
    std::cout << std::endl;

    // Test 1
    {
        Eigen::Vector4f origin(0, 0, 0, 1);
        Eigen::Vector4f result = view * origin;
        std::cout << "Test 1 - Origin in camera space: ("
                  << result.x() << ", " << result.y() << ", " << result.z() << ")"
                  << "  expected: (0, 0, -5)" << std::endl;
    }

    // Test 2
    {
        Eigen::Vector4f eye(0, 0, 5, 1);
        Eigen::Vector4f result = view * eye;
        std::cout << "Test 2 - Eye in camera space: ("
                  << result.x() << ", " << result.y() << ", " << result.z() << ")"
                  << "  expected: (0, 0, 0)" << std::endl;
    }

    // Test 3
    {
        Eigen::Vector4f target(0, 0, 0, 1);
        Eigen::Vector4f result = view * target;
        std::cout << "Test 3 - Target in camera space: ("
                  << result.x() << ", " << result.y() << ", " << result.z() << ")"
                  << "  expected: (0, 0, -5)" << std::endl;
    }

    // Test 4
    {
        Eigen::Vector4f world_up(0, 1, 0, 0);
        Eigen::Vector4f result = view * world_up;
        std::cout << "Test 4 - World up in camera space: ("
                  << result.x() << ", " << result.y() << ", " << result.z() << ")"
                  << "  expected: (0, 1, 0)" << std::endl;
    }

    // Test 5
    {
        Eigen::Vector4f world_x(1, 0, 0, 0);
        Eigen::Vector4f result = view * world_x;
        std::cout << "Test 5 - World X in camera space: ("
                  << result.x() << ", " << result.y() << ", " << result.z() << ")"
                  << "  expected: (1, 0, 0)" << std::endl;
    }

    // Test 6
    {
        Eigen::Vector4f p(1, 0, 0, 1);
        Eigen::Vector4f result = view * p;
        std::cout << "Test 6 - Right point in camera space: ("
                  << result.x() << ", " << result.y() << ", " << result.z() << ")"
                  << "  expected: (1, 0, -5)" << std::endl;
    }

    // Test 7
    {
        Eigen::Vector4f p(0, 1, 0, 1);
        Eigen::Vector4f result = view * p;
        std::cout << "Test 7 - Up point in camera space: ("
                  << result.x() << ", " << result.y() << ", " << result.z() << ")"
                  << "  expected: (0, 1, -5)" << std::endl;
    }

    // Test 8
    {
        Camera cam2;
        cam2.eye_pos = Eigen::Vector3f(5, 0, 0);
        cam2.target_pos = Eigen::Vector3f(0, 0, 0);
        cam2.up_dir = Eigen::Vector3f(0, 1, 0);
        Eigen::Matrix4f view2 = cam2.get_view_matrix();

        Eigen::Vector4f origin(0, 0, 0, 1);
        Eigen::Vector4f result = view2 * origin;
        std::cout << "Test 8 - Rotated camera, origin in camera space: ("
                  << result.x() << ", " << result.y() << ", " << result.z() << ")"
                  << "  expected: (0, 0, -5)" << std::endl;
    }

    std::cout << std::endl;
    std::cout << "Key checks:" << std::endl;
    std::cout << "  Z < 0 -> point is in front of camera" << std::endl;
    std::cout << "  X > 0 -> point is to the right of camera" << std::endl;
    std::cout << "  Y > 0 -> point is above camera" << std::endl;
}

void Test_projection_matrix() {
    Camera camera;
    // Default: fov=45, aspect=1.333, near=0.1, far=100

    Eigen::Matrix4f proj = camera.get_projection_matrix();

    std::cout << std::endl;
    std::cout << "===== Projection Matrix Tests =====" << std::endl;
    std::cout << "Convention: near plane -> NDC z=1, far plane -> NDC z=-1" << std::endl;
    std::cout << std::endl;

    float n = camera.zNear;
    float f = camera.zFar;
    float half_fov = camera.fov / 2.0f * M_PI / 180.0f;
    float t = std::tan(half_fov) * n;
    float b = -t;
    float r = camera.aspect_ratio * t;
    float l = -r;
    std::cout<<"["<<f<<","<<n<<"]"<<" "<<"["<<b<<","<<t<<"]"<<" "<<"["<<l<<","<<r<<"]"<<std::endl;
    // Test 1: near center -> NDC (0, 0, 1)
    {
        Eigen::Vector4f p(0, 0, -n, 1);
        Eigen::Vector4f clip = proj * p;
        std::cout<<clip.x()<<" "<<clip.y()<<" "<<clip.z()<<" "<<clip.w()<<std::endl;
        Eigen::Vector3f ndc(clip.x() / clip.w(), clip.y() / clip.w(), clip.z() / clip.w());
        std::cout << "Test 1 - Near center (0,0," << -n << ") -> NDC: ("
                  << ndc.x() << ", " << ndc.y() << ", " << ndc.z() << ")"
                  << "  expected: (0, 0, 1)" << std::endl;
    }

    // Test 2: far center -> NDC (0, 0, -1)
    {
        Eigen::Vector4f p(0, 0, -f, 1);
        Eigen::Vector4f clip = proj * p;
        Eigen::Vector3f ndc(clip.x() / clip.w(), clip.y() / clip.w(), clip.z() / clip.w());
        std::cout << "Test 2 - Far center (0,0," << -f << ") -> NDC: ("
                  << ndc.x() << ", " << ndc.y() << ", " << ndc.z() << ")"
                  << "  expected: (0, 0, -1)" << std::endl;
    }

    // Test 3: near top-right -> NDC (1, 1, 1)
    {
        Eigen::Vector4f p(r, t, -n, 1);
        Eigen::Vector4f clip = proj * p;
        Eigen::Vector3f ndc(clip.x() / clip.w(), clip.y() / clip.w(), clip.z() / clip.w());
        std::cout << "Test 3 - Near top-right (" << r << "," << t << "," << -n << ") -> NDC: ("
                  << ndc.x() << ", " << ndc.y() << ", " << ndc.z() << ")"
                  << "  expected: (1, 1, 1)" << std::endl;
    }

    // Test 4: near bottom-left -> NDC (-1, -1, 1)
    {
        Eigen::Vector4f p(-r, -t, -n, 1);
        Eigen::Vector4f clip = proj * p;
        Eigen::Vector3f ndc(clip.x() / clip.w(), clip.y() / clip.w(), clip.z() / clip.w());
        std::cout << "Test 4 - Near bottom-left (" << -r << "," << -t << "," << -n << ") -> NDC: ("
                  << ndc.x() << ", " << ndc.y() << ", " << ndc.z() << ")"
                  << "  expected: (-1, -1, 1)" << std::endl;
    }

    // Test 5: far top-right -> NDC (1, 1, -1)
    {
        float r_far = r * f / n;
        float t_far = t * f / n;
        Eigen::Vector4f p(r_far, t_far, -f, 1);
        Eigen::Vector4f clip = proj * p;
        Eigen::Vector3f ndc(clip.x() / clip.w(), clip.y() / clip.w(), clip.z() / clip.w());
        std::cout << "Test 5 - Far top-right (" << r_far << "," << t_far << "," << -f << ") -> NDC: ("
                  << ndc.x() << ", " << ndc.y() << ", " << ndc.z() << ")"
                  << "  expected: (1, 1, -1)" << std::endl;
    }

    // Test 6: far bottom-left -> NDC (-1, -1, -1)
    {
        float r_far = r * f / n;
        float t_far = t * f / n;
        Eigen::Vector4f p(-r_far, -t_far, -f, 1);
        Eigen::Vector4f clip = proj * p;
        Eigen::Vector3f ndc(clip.x() / clip.w(), clip.y() / clip.w(), clip.z() / clip.w());
        std::cout << "Test 6 - Far bottom-left (" << -r_far << "," << -t_far << "," << -f << ") -> NDC: ("
                  << ndc.x() << ", " << ndc.y() << ", " << ndc.z() << ")"
                  << "  expected: (-1, -1, -1)" << std::endl;
    }

    // Test 7: w_clip should equal z_camera (negative for near)
    {
        Eigen::Vector4f p(0, 0, -n, 1);
        Eigen::Vector4f clip = proj * p;
        std::cout << "Test 7 - w_clip for near center: " << clip.w()
                  << "  expected: " << -n << " (= z_camera)" << std::endl;
    }

    // Test 8: origin (z=0) w_clip = 0
    {
        Eigen::Vector4f p(0, 0, 0, 1);
        Eigen::Vector4f clip = proj * p;
        std::cout << "Test 8 - w_clip for origin (z=0): " << clip.w()
                  << "  expected: 0" << std::endl;
    }

    // Test 9: camera space X axis direction preserved in NDC X
    {
        Eigen::Vector4f p(r, 0, -n, 1);
        Eigen::Vector4f clip = proj * p;
        float ndc_x = clip.x() / clip.w();
        std::cout << "Test 9 - Right edge point NDC x: " << ndc_x
                  << "  expected: 1 (positive X = right in NDC)" << std::endl;
    }

    // Test 10: camera space Y axis direction preserved in NDC Y
    {
        Eigen::Vector4f p(0, t, -n, 1);
        Eigen::Vector4f clip = proj * p;
        float ndc_y = clip.y() / clip.w();
        std::cout << "Test 10 - Top edge point NDC y: " << ndc_y
                  << "  expected: 1 (positive Y = up in NDC)" << std::endl;
    }
    // Test 11: camera space Z axis direction preserved in NDC Z
    {
        Eigen::Vector4f a(0,0,-0.1,1),b(0,0,-1,1),c(0,0,-100,1);
        Eigen::Vector4f clip1=proj*a,clip2=proj*b,clip3=proj*c;
        Eigen::Vector3f ndc1(clip1.x()/clip1.w(),clip1.y()/clip1.w(),clip1.z()/clip1.w());
        Eigen::Vector3f ndc2(clip2.x()/clip2.w(),clip2.y()/clip2.w(),clip2.z()/clip2.w());
        Eigen::Vector3f ndc3(clip3.x()/clip3.w(),clip3.y()/clip3.w(),clip3.z()/clip3.w());
        std::cout << "Test 11 - Depth test: ndc1.z=" << ndc1.z() << ", ndc2.z=" << ndc2.z() << ", ndc3.z=" << ndc3.z()<<std::endl;
                 
    }

    std::cout << std::endl;
    std::cout << "Key checks:" << std::endl;
    std::cout << "  near center  -> NDC (0, 0,  1)" << std::endl;
    std::cout << "  far center   -> NDC (0, 0, -1)" << std::endl;
    std::cout << "  near corners -> NDC (1/-1, 1/-1,  1)" << std::endl;
    std::cout << "  far corners  -> NDC (1/-1, 1/-1, -1)" << std::endl;
    std::cout << "  w_clip = z_camera (negative, GAMES101 convention)" << std::endl;
    std::cout << "  NDC X: +right, -left" << std::endl;
    std::cout << "  NDC Y: +up, -down" << std::endl;
    std::cout << "  NDC Z: near=1, far=-1" << std::endl;
}
int main() {
    Test_view_matrix();
    Test_projection_matrix();
    return 0;
}
