#include <cmath>
#include "tgaimage.h"
#include "model.h"
#include <tuple>
#include <iostream>
#include<algorithm>
constexpr int width  = 800;
constexpr int height = 800;
constexpr TGAColor white   = {255, 255, 255, 255}; // attention, BGRA order
constexpr TGAColor green   = {  0, 255,   0, 255};
constexpr TGAColor red     = {  0,   0, 255, 255};
constexpr TGAColor blue    = {255, 128,  64, 255};
constexpr TGAColor yellow  = {  0, 200, 255, 255};


void Drawline(int ax, int ay, int bx, int by, TGAImage &framebuffer, TGAColor color) {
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
void Drawtriangle(int ax, int ay, int bx, int by, int cx, int cy, TGAImage &framebuffer, TGAColor color) {
    Drawline(ax, ay, bx, by, framebuffer, color);
    Drawline(bx, by, cx, cy, framebuffer, color);
    Drawline(cx, cy, ax, ay, framebuffer, color);
}

float cross2D(float ax, float ay, float bx, float by) {
    return ax * by - ay * bx;
}

bool isInTriangleFor2D(int x, int y, int ax, int ay, int bx, int by, int cx, int cy) {
    float cross0 = cross2D(bx - ax, by - ay, x - ax, y - ay);
    float cross1 = cross2D(cx - bx, cy - by, x - bx, y - by);
    float cross2 = cross2D(ax - cx, ay - cy, x - cx, y - cy);

    return (cross0 >= 0 && cross1 >= 0 && cross2 >= 0) || 
           (cross0 <= 0 && cross1 <= 0 && cross2 <= 0);
}

void FillTriangle(int ax,int ay,int bx,int by,int cx,int cy,TGAImage &framebuffer,TGAColor color){
    int xmin=std::min({ax,bx,cx});
    int ymin=std::min({ay,by,cy});
    int xmax=std::max({ax,bx,cx});
    int ymax=std::max({ay,by,cy});
    
    for (int x = xmin; x <= xmax; x++) {
        for (int y = ymin; y <= ymax; y++) {
            if (isInTriangleFor2D(x, y, ax, ay, bx, by, cx, cy)) {
                framebuffer.set(x, y, color);
            }
        }
    }
}

std::tuple<int,int> project(Vec3f v){
    return {static_cast<int>((v.x+1.)*width/2.),
            static_cast<int>((v.y+1.)*height/2.)};
}


int main(int argc, char** argv) {
    
    if(argc!=2) {
        std::cerr << "Usage: " << argv[0] << std::endl;
        return 1;
    }

    Model model(argv[1]);
    TGAImage framebuffer(width, height, TGAImage::RGB);
    Drawtriangle(  7, 45, 35, 100, 45,  60, framebuffer, red);
    FillTriangle(  7, 45, 35, 100, 45,  60, framebuffer, red);
    Drawtriangle(120, 35, 90,   5, 45, 110, framebuffer, white);
    FillTriangle(120, 35, 90,   5, 45, 110, framebuffer, white);
    Drawtriangle(115, 83, 80,  90, 85, 120, framebuffer, green);
    FillTriangle(115, 83, 80,  90, 85, 120, framebuffer, green);
    framebuffer.write_tga_file("Triangle.tga");

    for (int i=0; i<model.nfaces(); i++) { // iterate through all triangles
        auto [ax, ay] = project(model.vert(i, 0));
        auto [bx, by] = project(model.vert(i, 1));
        auto [cx, cy] = project(model.vert(i, 2));
        TGAColor rnd;
        for (int c=0; c<3; c++) rnd[c] = std::rand()%255;
        FillTriangle(ax, ay, bx, by, cx, cy, framebuffer, rnd);
    }

    framebuffer.write_tga_file("framebuffer.tga");

    return 0;
}

