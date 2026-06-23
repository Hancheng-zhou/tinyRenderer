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
        std::vector<Vec3f> verts_;
        std::vector<Vec3f> norms_;
        std::vector<int> faces_index;
    public:
        Model(const std::string filename);
        int nverts() const;
        int nfaces() const;
        Vec3f vert(const int i) const;
        Vec3f vert(const int iface, const int nthvert) const;
};