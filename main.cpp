#include <cmath>
#include "tgaimage.h"
#include "model.h"
#include <tuple>
#include <iostream>
#include<algorithm>
#include<Eigen/Dense>
#include "Camera.h"
#include "ScreenTransform.h"
#include "Rasterization.h"
#include "Shading.h"
#include "Struct.h"
constexpr int width  = 1920;
constexpr int height = 1080;
constexpr TGAColor white   = {255, 255, 255, 255}; // attention, BGRA order
constexpr TGAColor green   = {  0, 255,   0, 255};
constexpr TGAColor red     = {  0,   0, 255, 255};
constexpr TGAColor blue    = {255, 128,  64, 255};
constexpr TGAColor yellow  = {  0, 200, 255, 255};



// model matrix
Eigen::Matrix4f get_rotation_matrix(float angle, Eigen::Vector3f axis) {
    axis.normalize();
    float rad = angle * M_PI / 180.0f;
    
    float cos_theta = std::cos(rad);
    float sin_theta = std::sin(rad);
    
    Eigen::Matrix3f R = Eigen::Matrix3f::Identity() * cos_theta +
                        (1 - cos_theta) * axis * axis.transpose() +
                        sin_theta * (Eigen::Matrix3f() << 0, -axis.z(), axis.y(),
                                                          axis.z(), 0, -axis.x(),
                                                          -axis.y(), axis.x(), 0).finished();
    
    Eigen::Matrix4f rotation = Eigen::Matrix4f::Identity();
    rotation.block<3, 3>(0, 0) = R;
    return rotation;
}

Eigen::Matrix4f get_translation_matrix(Eigen::Vector3f translation) {
    Eigen::Matrix4f translation_matrix = Eigen::Matrix4f::Identity();
    translation_matrix(0, 3) = translation.x();
    translation_matrix(1, 3) = translation.y();
    translation_matrix(2, 3) = translation.z();
    return translation_matrix;
}
Eigen::Matrix4f get_scaling_matrix(Eigen::Vector3f scaling) {
    Eigen::Matrix4f scaling_matrix = Eigen::Matrix4f::Identity();
    scaling_matrix(0, 0) = scaling.x();
    scaling_matrix(1, 1) = scaling.y();
    scaling_matrix(2, 2) = scaling.z();
    return scaling_matrix;
}
Eigen::Matrix4f get_viewport_matrix(int width,int height){
    Eigen::Matrix4f viewport = Eigen::Matrix4f::Identity();
    viewport << width/2.0, 0, 0, width/2.0,
                0, height/2.0, 0, height/2.0,
                0, 0, 1, 0,
                0, 0, 0, 1;
    return viewport;
}
void Initial_ShaderPayload(ScreenVertex& v0,ScreenVertex& v1,ScreenVertex& v2,ShaderPayload& sp0,ShaderPayload& sp1,ShaderPayload& sp2,
                            Eigen::Vector3f& light_dir,Eigen::Vector3f& light_color,const Camera& camera)
{
        sp0.worldPos = v0.worldPos;
        sp1.worldPos = v1.worldPos;
        sp2.worldPos = v2.worldPos;
        
        sp0.normal = v0.normal;
        sp1.normal = v1.normal;
        sp2.normal = v2.normal;
        
        sp0.viewDir = camera.eye_pos - v0.worldPos;
        sp1.viewDir = camera.eye_pos - v1.worldPos;
        sp2.viewDir = camera.eye_pos - v2.worldPos;

        sp0.lightDir = light_dir;
        sp1.lightDir = light_dir;
        sp2.lightDir = light_dir;

        sp0.lightColor = light_color;
        sp1.lightColor = light_color;
        sp2.lightColor = light_color;
}



int main(int argc, char** argv) {
    
    if(argc!=2) {
        std::cerr << "Usage: " << argv[0] << std::endl;
        return 1;
    }

    Model obj(argv[1]);
    TGAImage framebuffer(width, height, TGAImage::RGB);
    Camera camera;
    Eigen::Vector3f rotationAxis(0.0f,1.0f,0.0f);
    float rotationAngle = 180.0f;
    Eigen::Vector3f translation(0.0f,0.0f,0.0f);
    Eigen::Vector3f scaling(3.0f,3.0f,3.0f);


    Eigen::Matrix4f model = get_scaling_matrix(scaling)*get_rotation_matrix(rotationAngle,rotationAxis)*get_translation_matrix(translation);
    Eigen::Matrix4f view = camera.get_view_matrix();
    Eigen::Matrix4f projection = camera.get_projection_matrix();
    Eigen::Matrix4f viewport = get_viewport_matrix(width,height);
    std::vector<float> depthbuffer(width*height);
    Eigen::Vector3f light_dir = Eigen::Vector3f(-0.5f,-1.0f,0.5f).normalized();
    Eigen::Vector3f light_color = Eigen::Vector3f(1.0f,1.0f,1.0f);

    ClearDepthbuffer(depthbuffer);

    auto clipVertices = transformVertices(obj.get_verts(), obj.get_norms(),model, view, projection,viewport);

    // For each face: clip then rasterize.
    // screenVerts holds the original 3 ScreenVertex entries per face;
    // clipTrianglesToScreen may produce 0..N triangles whose new
    // intersection vertices are NOT in screenVerts -- they only exist
    // inside the local `clipped` vector and are passed straight to
    // DrawTriangleSolid.
    for (int i = 0; i < obj.nfaces(); i++) {
        int idx0 = obj.faces_[i].v0_idx;
        int idx1 = obj.faces_[i].v1_idx;
        int idx2 = obj.faces_[i].v2_idx;
        ScreenVertex& v0 = clipVertices[idx0];
        ScreenVertex& v1 = clipVertices[idx1];
        ScreenVertex& v2 = clipVertices[idx2];
        ShaderPayload sp0,sp1,sp2;


        std::vector<ScreenVertex> clipped =
            clipTrianglesToScreen(v0, v1, v2, viewport);

        for (size_t t = 0; t + 2 < clipped.size(); t += 3) {
            Initial_ShaderPayload(clipped[t],clipped[t+1],clipped[t+2],sp0,sp1,sp2,light_dir,light_color,camera);
            DrawTriangleSolid(framebuffer,width,height,clipped[t],clipped[t+1],clipped[t+2],depthbuffer,sp0,sp1,sp2);
        }
    }



    


    framebuffer.write_tga_file("framebuffer.tga");

    return 0;
}

