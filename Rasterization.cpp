#include "Rasterization.h"
#include <tuple>
#include "ScreenTransform.h"
#include "Shading.h"
void Drawline(
    int ax, int ay, int bx, int by, TGAImage &framebuffer, TGAColor color){
    bool steep = std::abs(ax-bx) < std::abs(ay-by);
    if (steep) { // if the line is steep, we transpose the image
        std::swap(ax, ay);
        std::swap(bx, by);
    }
    if (ax>bx) { // make it left−to−right
        std::swap(ax, bx);
        std::swap(ay, by);
    }
    int y = ay;
    int ierror = 0;
    for (int x=ax; x<=bx; x++) {
        if (steep) // if transposed, de−transpose
            framebuffer.set(y, x, color);
        else
            framebuffer.set(x, y, color);
        ierror += 2 * std::abs(by-ay);
        if (ierror > bx - ax) {
            y += by > ay ? 1 : -1;
            ierror -= 2 * (bx-ax);
        }
    }
}

void DrawtriangleWireFrame(int ax, int ay, int bx, int by, int cx, int cy, TGAImage &framebuffer, TGAColor color) {
    Drawline(ax, ay, bx, by, framebuffer, color);
    Drawline(bx, by, cx, cy, framebuffer, color);
    Drawline(cx, cy, ax, ay, framebuffer, color);
}

float cross2D(float ax, float ay, float bx, float by) {
    return ax * by - ay * bx;
}
std::tuple<float,float,float>  get_barycentric(
    float ax,float ay,
    float bx,float by,
    float cx,float cy,
    float x,float y)
    {
        float alpha = cross2D(bx-ax, by-ay, x-ax, y-ay) / cross2D(bx-ax, by-ay, cx-ax, cy-ay);
        float beta = cross2D(cx-bx, cy-by, x-bx, y-by) / cross2D(cx-bx, cy-by, ax-bx, ay-by);
        float gamma = 1 - alpha - beta;
        return std::make_tuple(alpha, beta, gamma);

}

void DrawTriangleSolid(
    TGAImage &framebuffer,
    int width,int height,
    ScreenVertex &v0,ScreenVertex &v1,ScreenVertex &v2,std::vector<float>& depthbuffer,ShaderPayload& sp0,ShaderPayload& sp1,ShaderPayload& sp2)
{
    int ax = v0.pos.x(),bx=v1.pos.x(),cx=v2.pos.x();
    int ay = v0.pos.y(),by=v1.pos.y(),cy=v2.pos.y();

    int xmin=std::max(0,std::min({ax,bx,cx}));
    int ymin=std::max(0,std::min({ay,by,cy}));
    int xmax=std::min(width-1,std::max({ax,bx,cx}));
    int ymax=std::min(height-1,std::max({ay,by,cy}));
    
    float abx=bx-ax,aby=by-ay;
    float bcx=cx-bx,bcy=cy-by;
    float cax=ax-cx,cay=ay-cy;

    for (int x = xmin; x <= xmax; x++) {
        for (int y = ymin; y <= ymax; y++) {
            float cross0=cross2D(abx,aby,x-ax,y-ay);
            float cross1=cross2D(bcx,bcy,x-bx,y-by);
            float cross2=cross2D(cax,cay,x-cx,y-cy);
            if((cross0>=0&&cross1>=0&&cross2>=0)||(cross0<=0&&cross1<=0&&cross2<=0))
            {
                float area = cross2D(bx-ax,by-ay,cx-ax,cy-ay);
                auto [alpha,beta,gamma]=get_barycentric(ax,ay,bx,by,cx,cy,x,y);
                float depth = alpha*v0.depth+beta*v1.depth+gamma*v2.depth;
                int index = y*width+x;
                if(depth>depthbuffer[index]){
                    depthbuffer[index]=depth;
                    Eigen::Vector3f color=shadeFragment(sp0,sp1,sp2,alpha,beta,gamma,v0.clipPos.w(),v1.clipPos.w(),v2.clipPos.w(),shaderPhong);
                    framebuffer.set(x,y,toTGAColor(color));
                }
            
            }
        }
    }
}

void ClearDepthbuffer(std::vector<float> &depthbuffer){
    std::fill(depthbuffer.begin(),depthbuffer.end(),-1.0f);
}