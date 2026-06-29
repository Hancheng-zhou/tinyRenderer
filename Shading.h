#ifndef SHADING_H
#define SHADING_H

#include <Eigen/Dense>
#include "tgaimage.h"
#include "Struct.h"

// Fragment shader signature: takes a payload, returns a color in [0,1].
typedef Eigen::Vector3f (*FragmentShader)(const ShaderPayload& p);

// Convert a [0,1] color to TGAColor.
inline TGAColor toTGAColor(const Eigen::Vector3f& c) {
    auto clamp01 = [](float x) {
        return x < 0.0f ? 0.0f : (x > 1.0f ? 1.0f : x);
    };
    unsigned char r = static_cast<unsigned char>(clamp01(c.x()) * 255.0f);
    unsigned char g = static_cast<unsigned char>(clamp01(c.y()) * 255.0f);
    unsigned char b = static_cast<unsigned char>(clamp01(c.z()) * 255.0f);
    return TGAColor{r, g, b, 255};
}

// -------- Built-in shaders --------

// Flat color (no lighting). Returns the diffuse coefficient as-is.
Eigen::Vector3f shaderFlat(const ShaderPayload& p);

// Ambient term: k_a * lightColor.
Eigen::Vector3f shaderAmbient(const ShaderPayload& p);

// Lambertian diffuse: k_d * lightColor * max(0, n . l).
Eigen::Vector3f shaderLambert(const ShaderPayload& p);

// Blinn-Phong specular: k_s * lightColor * (n . h)^shininess.
Eigen::Vector3f shaderSpecular(const ShaderPayload& p);

// Full Phong: ambient + diffuse + specular.
Eigen::Vector3f shaderPhong(const ShaderPayload& p);

// -------- Per-pixel shading helper --------

// Interpolate 3 vertex ShaderPayloads to a fragment using barycentric (alpha, beta, gamma)
// with perspective correction (from clipPos.w). Then call `shader` to produce a color.
// The clipPos.w values are needed for perspective-correct 1/w interpolation.
inline Eigen::Vector3f shadeFragment(
    const ShaderPayload& sp0, const ShaderPayload& sp1, const ShaderPayload& sp2,
    float alpha, float beta, float gamma,
    float clipW0, float clipW1, float clipW2,
    FragmentShader shader)
{
    // Perspective-correct weights
    float w0 = 1.0f / clipW0;
    float w1 = 1.0f / clipW1;
    float w2 = 1.0f / clipW2;
    float inv_w = alpha * w0 + beta * w1 + gamma * w2;

    // Interpolate world-space position and normal
    ShaderPayload p;
    p.worldPos = (alpha * sp0.worldPos * w0 + beta * sp1.worldPos * w1 + gamma * sp2.worldPos * w2) / inv_w;
    p.normal   = (alpha * sp0.normal   * w0 + beta * sp1.normal   * w1 + gamma * sp2.normal   * w2) / inv_w;
    p.normal.normalize();

    // Recompute viewDir from the interpolated worldPos
    // cameraPos is the same for all 3 vertices: cameraPos = sp0.worldPos + sp0.viewDir * |sp0.viewDir|
    // But viewDir in ShaderPayload is not normalized, so we can reconstruct:
    Eigen::Vector3f cameraPos = sp0.worldPos + sp0.viewDir;
    p.viewDir = (cameraPos - p.worldPos).normalized();

    // Uniform per-triangle values (same for all 3 vertices)
    p.lightDir   = sp0.lightDir;
    p.lightColor = sp0.lightColor;
    p.material   = sp0.material;

    p.depth = (alpha * sp0.depth * w0 + beta * sp1.depth * w1 + gamma * sp2.depth * w2) / inv_w;

    return shader(p);
}

#endif // SHADING_H
