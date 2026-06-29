#pragma once
#include <vector>
#include <string>
#include <Eigen/Dense>
#include "Struct.h"

class Model{
    private:
        std::vector<Eigen::Vector4f> verts_;
        std::vector<Eigen::Vector4f> norms_;
    public:
        std::vector<FaceByIndex> faces_;
        Model(const std::string filename);
        int nverts() const;
        int nnorms() const;
        int nfaces() const;
        Eigen::Vector4f vert(const int i) const;
        Eigen::Vector4f vert(const int iface, const int nthvert) const;
        std::vector<Eigen::Vector4f> get_verts() const { return verts_; }
        std::vector<Eigen::Vector4f> get_norms() const { return norms_; }
};
