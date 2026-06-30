#include "PathNode.h"

using namespace std;

PathNode::PathNode(){
    this->name = "";
    this->f = 0;
    this->g = 0;
    this->h = 0;
    this->next = nullptr;
}
PathNode :: PathNode(string n, double f_val, double g_val, double h_val){
    this->name = n;
    this->f = f_val;
    this->g = g_val;
    this->h = h_val;
    this->next = nullptr;
}