#include<iostream>
#include "model.h"
#include <sstream>
#include <fstream>
#include <stdexcept>
Model::Model(const std::string filename) {
    std::ifstream in;
    in.open(filename, std::ifstream::in);
    if(in.fail()){
        throw std::runtime_error("Failed to open file: " + filename);
    }    
    std::string line;
    while(std::getline(in, line)){
        std::istringstream iss(line);
        std::string prefix;
        char trash;

        iss >> prefix;
        if(prefix == "v"){
            Vec3f v;
            iss >> v.x >> v.y >> v.z;
            verts_.push_back(v);
        }
        else if(prefix == "vn"){
            Vec3f n;
            iss >> n.x >> n.y >> n.z;
            norms_.push_back(n);
        }
        else if(prefix == "f"){
            int v,vt,vn;
            int cnt=0;
            char trash;
            while(iss>>v>>trash>>vn>>trash>>vt){
                faces_index.push_back(v-1);
                cnt++;
            }
            if(cnt!=3){
                throw std::runtime_error("Error: the obj file is not a triangle mesh");
            }
        }
    }
}

int Model::nverts() const{
    return (int)verts_.size();
}

int Model::nfaces() const{
    return (int)faces_index.size()/3;
}

Vec3f Model::vert(const int i) const{
    return verts_[i];
}
Vec3f Model::vert(const int iface, const int nthvert) const{
    return verts_[faces_index[iface*3+nthvert]];
}

