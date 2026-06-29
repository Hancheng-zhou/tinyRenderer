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
            Eigen::Vector4f v;
            iss >> v.x() >> v.y() >> v.z();
            verts_.push_back(v);
        }
        else if(prefix == "vn"){
            Eigen::Vector4f n;
            iss >> n.x() >> n.y() >> n.z();
            norms_.push_back(n);
        }
        else if(prefix == "f"){
            int v,vt,vn;
            int cnt=0;
            char trash;
            FaceByIndex f;
            std::vector<int> v_index(3,-1);
            while(iss>>v>>trash>>vn>>trash>>vt){
                v_index[cnt]=v-1;
                cnt++;
            }
            if(cnt!=3){
                throw std::runtime_error("Error: the obj file is not a triangle mesh");
            }
            f.v0_idx = v_index[0];
            f.v1_idx = v_index[1];
            f.v2_idx = v_index[2];
            faces_.push_back(f);
        }
    }
}

int Model::nverts() const{
    return (int)verts_.size();
}

int Model::nfaces() const{
    return (int)faces_.size();
}
int Model::nnorms() const{
    return (int)norms_.size();
}
Eigen::Vector4f Model::vert(const int i) const{
    return verts_[i];
}
Eigen::Vector4f Model::vert(const int iface, const int nthvert) const{
    if(nthvert==0)
        return verts_[faces_[iface].v0_idx];
    else if(nthvert==1)
        return verts_[faces_[iface].v1_idx];
    else if(nthvert==2)
        return verts_[faces_[iface].v2_idx];
    else
        throw std::runtime_error("Error: nthvert must be 0,1,2");


}



