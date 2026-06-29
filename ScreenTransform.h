#ifndef TRANSFORM_H
#define TRANSFORM_H

#include <Eigen/Dense>
#include <vector>
#include "Struct.h"

std::vector<ScreenVertex> transformVertices(
    const std::vector<Eigen::Vector4f>& verts,
    const std::vector<Eigen::Vector4f>& norms,
    const Eigen::Matrix4f& model,
    const Eigen::Matrix4f& view,
    const Eigen::Matrix4f& projection,
    const Eigen::Matrix4f& viewport
);

// Clip a triangle against the view frustum (Sutherland-Hodgman).
// Returns 0 / 3 / 6 / 9 ... ScreenVertex entries; every 3 form one screen-space triangle.
std::vector<ScreenVertex> clipTrianglesToScreen(
    const ScreenVertex& v0,
    const ScreenVertex& v1,
    const ScreenVertex& v2,
    const Eigen::Matrix4f& viewport
);

#endif // TRANSFORM_H
