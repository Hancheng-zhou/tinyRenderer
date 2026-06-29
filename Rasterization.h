#include <Eigen/Dense>
#include "ScreenTransform.h"
#include "tgaimage.h"
#include<tuple>

void Drawline(int ax, int ay, int bx, int by, TGAImage &framebuffer, TGAColor color);
void DrawtriangleWireFrame(int ax, int ay, int bx, int by, int cx, int cy, TGAImage &framebuffer, TGAColor color);
float cross2D(float ax, float ay, float bx, float by);

void DrawTriangleSolid(
    TGAImage &framebuffer,
    int width,int height,
    ScreenVertex &v0,ScreenVertex &v1,ScreenVertex &v2,std::vector<float>& depthbuffer,ShaderPayload& sp0,ShaderPayload& sp1,ShaderPayload& sp2);
void ClearDepthbuffer(std::vector<float> &depthbuffer);
std::tuple<float,float,float>  get_barycentric(
    float ax,float ay,
    float bx,float by,
    float cx,float cy,
    float x,float y);
