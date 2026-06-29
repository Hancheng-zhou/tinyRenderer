#include "Shading.h"

Eigen::Vector3f shaderFlat(const ShaderPayload& p) {
    return p.material.k_d;
}

Eigen::Vector3f shaderAmbient(const ShaderPayload& p) {
    return p.material.k_a.cwiseProduct(p.lightColor);
}

Eigen::Vector3f shaderLambert(const ShaderPayload& p) {
    Eigen::Vector3f n = p.normal.normalized();
    Eigen::Vector3f l = p.lightDir.normalized();
    float diff = std::max(0.0f, n.dot(l));
    Eigen::Vector3f diffuse = p.material.k_d.cwiseProduct(p.lightColor) * diff;
    return diffuse;
}

Eigen::Vector3f shaderSpecular(const ShaderPayload& p) {
    Eigen::Vector3f n = p.normal.normalized();
    Eigen::Vector3f l = p.lightDir.normalized();
    Eigen::Vector3f v = p.viewDir.normalized();
    Eigen::Vector3f h = (l + v).normalized();
    float spec = std::pow(std::max(0.0f, n.dot(h)),p.material.shininess);
    Eigen::Vector3f specular = p.material.k_s.cwiseProduct(p.lightColor) * spec;
    return specular;
}
Eigen::Vector3f shaderPhong(const ShaderPayload& p) {

    Eigen::Vector3f ambient  = shaderAmbient(p);
    Eigen::Vector3f diffuse  = shaderLambert(p);
    Eigen::Vector3f specular = shaderSpecular(p);

    return ambient + diffuse + specular;
}
