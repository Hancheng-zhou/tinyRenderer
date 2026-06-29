#ifndef STRUCT_H
#define STRUCT_H

#include <Eigen/Dense>

// ===================== Model =====================

struct FaceByIndex {
    int v0_idx, v1_idx, v2_idx;
};

// ===================== Lighting =====================

struct Light {
    Eigen::Vector3f lightDir;
    Eigen::Vector3f lightColor;
    float intensity = 1.0f;
};

// ===================== Shading =====================

struct Material {
    Eigen::Vector3f k_a;          // ambient reflectance
    Eigen::Vector3f k_d;          // diffuse reflectance (= "color")
    Eigen::Vector3f k_s;          // specular reflectance
    float shininess = 64.0f;      // Phong exponent

    Material() {
        k_a = Eigen::Vector3f(0.1f, 0.1f, 0.1f);
        k_d = Eigen::Vector3f(0.8f, 0.8f, 0.8f);
        k_s = Eigen::Vector3f(0.3f, 0.3f, 0.3f);
    }
};

struct ShaderPayload {
    Eigen::Vector3f worldPos;        // world-space position of the fragment
    Eigen::Vector3f normal;          // world-space normal
    Eigen::Vector3f viewDir;         // unit vector from fragment to camera
    Eigen::Vector3f lightDir;        // unit vector from fragment to light source
    Eigen::Vector3f lightColor;      // light source color/intensity
    Material material;
    float depth;                     // for fog / debug
};

// ===================== Screen Transform =====================

struct ScreenVertex {
    Eigen::Vector4f clipPos;    // clip space (xc, yc, zc, wc)
    Eigen::Vector4f pos;        // screen space (xs, ys, depth, 1)
    Eigen::Vector3f worldPos;   // world space
    Eigen::Vector3f normal;     // world space normal
    float depth;                // NDC z, in [-1, 1]
};

#endif // STRUCT_H
