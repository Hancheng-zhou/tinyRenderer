#ifndef CAMERA_HPP
#define CAMERA_HPP

#include <Eigen/Dense>
#include <cmath>
#include <iostream>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

class Camera {
public:
    Eigen::Vector3f eye_pos;
    Eigen::Vector3f target_pos;
    Eigen::Vector3f up_dir;
    float fov;
    float aspect_ratio;
    float zNear;
    float zFar;

    Camera() {
        eye_pos = Eigen::Vector3f(0, 0, 5);
        target_pos = Eigen::Vector3f(0, 0, 0);
        up_dir = Eigen::Vector3f(0, 1, 0);
        fov = 90;
        aspect_ratio = 1.778f;
        zNear = 0.1f;
        zFar = 100.0f;
    }

    Eigen::Matrix4f get_view_matrix() {
        Eigen::Matrix4f Rview = Eigen::Matrix4f::Identity();
        Eigen::Matrix4f Tview = Eigen::Matrix4f::Identity();
        Tview << 1, 0, 0, -eye_pos.x(),
                 0, 1, 0, -eye_pos.y(),
                 0, 0, 1, -eye_pos.z(),
                 0, 0, 0, 1;
        Eigen::Vector3f t = up_dir.normalized();
        Eigen::Vector3f g = (target_pos - eye_pos).normalized();
        Eigen::Vector3f gt = g.cross(t).normalized();
        Rview << gt.x(), gt.y(), gt.z(), 0,
                 t.x(), t.y(), t.z(), 0,
                 -g.x(), -g.y(), -g.z(), 0,
                 0, 0, 0, 1;
        return Rview * Tview;
    }

    Eigen::Matrix4f get_projection_matrix() {
        Eigen::Matrix4f projection = Eigen::Matrix4f::Identity();
        float t_angle = fov / 2.0 / 180.0 * M_PI;
        float n = zNear, f = zFar;
        float t = std::tan(t_angle) * abs(n);
        float b = -t;
        float r = aspect_ratio * t;
        float l = -r;
        Eigen::Matrix4f ortho;
        ortho << 2/(r-l), 0, 0, -(r+l)/(r-l),
                 0, 2/(t-b), 0, -(t+b)/(t-b),
                 0, 0, 2/(-n+f), -(-n-f)/(-n+f),
                 0, 0, 0, 1;

        Eigen::Matrix4f persp2ortho;
        persp2ortho << -n, 0, 0, 0,
                       0, -n, 0, 0,
                       0, 0, -(n+f), -n*f,
                       0, 0, 1, 0;

        projection = ortho * persp2ortho * projection;
        return projection;
    }

    
    
};

#endif // CAMERA_HPP




