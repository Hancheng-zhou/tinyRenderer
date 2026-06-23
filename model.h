#pragma once
#include <vector>
#include <string>
typedef struct{
    float u,v;
} Vec2f;

typedef struct{
    float x,y,z;
} Vec3f;

typedef struct{
    float x,y,z,w;
} Vec4f;
class Model{
    private:
        std::vector<Vec3f> verts_; //存储所有点
        std::vector<Vec3f> norms_; //存储所有法线
        std::vector<int> faces_index; //存储所有面
    public:
        Model(const std::string filename);
        int nverts() const;
        int nfaces() const;
        Vec3f vert(const int i) const;
        Vec3f vert(const int iface, const int nthvert) const;
};