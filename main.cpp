#include <iostream>
#include <string>
#include <vector>
#include "PathNode.h"
#include "Algo.h"

using namespace std;

//HÀM IN KẾT QUẢ
void printPath(PathNode* head) {
    cout << "Solution Path:\n";
    while (head != nullptr) {
        cout << "Node: " << head->name
                << " | f: " << head->f
                << " | g: " << head->g
                << " | h: " << head->h << "\n";

        head = head->next;
    }
}
// Hàm giải phóng bộ nhớ Linked List sau khi dùng
void freePath(PathNode* head){
    while(head != nullptr){
        PathNode* temp = head;
        head = head->next;
        delete temp;
    }
}

int main(){
    cout <<"---TEST CASE FOR A* ALGORITHMS---" << endl;
    //=============================================================================
    //=============================================================================

    cout <<"===TASK 1: SOCIAL NETWORK===" << endl;
    double adjMatrix[100][100] = {0.0};
    adjMatrix[0][1] = 1.0; adjMatrix[1][0] = 1.0;
    adjMatrix[1][2] = 1.0; adjMatrix[2][1] = 1.0;
    adjMatrix[0][2] = 4.0; adjMatrix[2][0] = 4.0;   //đường trực tiếp tốn 4.0

    PathNode* pathT1 = findSocialPath(adjMatrix, 0, 2);
    printPath(pathT1);
    freePath(pathT1);
    cout << endl;
    
    //============================================================================

    cout << "===TASK 2: DRONE DELIVERY===" << endl;
    double weightMatrix[100][100] = {0.0};
    int coords[100][2] = {0};

    //Đặt tọa độ cho các điểm
    coords[0][0] = 0; coords[0][1] = 0;   //điểm 0 - start point
    coords[1][0] = 0; coords[1][1] = 4;   //điểm 1
    coords[2][0] = 3; coords[2][1] = 0;   //điểm 2
    coords[3][0] = 3; coords[3][1] = 4;   //điểm 3 - goal point

    //Đặt trọng số cho các cạnh
    weightMatrix[0][1] = 4.0; weightMatrix[1][0] = 4.0;
    weightMatrix[0][2] = 3.0; weightMatrix[2][0] = 3.0;
    weightMatrix[1][3] = 3.0; weightMatrix[3][1] = 3.0;
    weightMatrix[2][3] = 4.0; weightMatrix[3][2] = 4.0; 

    //Thêm một đường chéo trực tiếp từ 0 đến 3 với trọng số bằng 5
    weightMatrix[0][3] = 5.0; weightMatrix[3][0] = 5.0;

    //MODE 1: MANHATTAN DISTANCE
    cout << "Mode 1 (Manhattan)" << endl;
    PathNode* pathT2_m1 = findDronePath(weightMatrix, coords, 0, 3, 1);
    printPath(pathT2_m1);
    freePath(pathT2_m1);

    //MODE 2: EUCLIDEAN DISTANCE
    cout <<"Mode 2 (Euclidean)" << endl;
    PathNode* pathT2_m2 = findDronePath(weightMatrix, coords, 0, 3, 2);
    printPath(pathT2_m2);
    freePath(pathT2_m2);

    //MODE 3: CHEBYSHEV DISTANCE
    cout << "Mode 3 (chebyshev)" << endl;
    PathNode* pathT2_m3 = findDronePath(weightMatrix, coords, 0, 3, 3);
    printPath(pathT2_m3);
    freePath(pathT2_m3);
    cout << endl;
    
    //=================================================================================

    cout <<"===TASK 3: WAREHOUSE ROBOT===" << endl;
    int warehouse[100][100] = {0};   //0 là đi được, 1 là vật cản
    int m = 5, n = 5;
    //Xây tường chặn ở cột 2(từ dòng 1 đến 3)
    warehouse[1][2] = 1;
    warehouse[2][2] = 1;
    warehouse[3][2] = 1;
    
    //Điểm bắt đầu (startX, startY) = (0,0)
    //Điểm đích (goalX, goalY) = (4,4)

    //MODE 1: MANHATTAN HEURISTIC
    cout <<"Mode 1 (Manhattan)" << endl;
    PathNode* pathT3_m1 = findWarehousePath(warehouse, m, n, 0, 0, 4, 4, 1);
    printPath(pathT3_m1);
    freePath(pathT3_m1);
    
    //MODE 2: CHEBYSHEV HEURISTIC
    cout << "Mode 2(Chebyshev)" << endl;
    PathNode* pathT3_m2 = findWarehousePath(warehouse, m, n, 0, 0, 4, 4, 2);
    printPath(pathT3_m2);
    freePath(pathT3_m2);
    cout << endl;
    
    //===============================================================================

    cout <<"===TASK 4: EVACUATION PLAN===" << endl;
    int floorPlan[100][100] = {0};
    double t4WeightMatrix[100][100] = {0.0};
    int fM = 5, fN = 5;            //Tòa nhà có kích thước 5x5

    //Xây dựng bức tường giả lập chặn lối đi thẳng trực tiếp
    floorPlan[1][1] = 1;
    floorPlan[1][2] = 1;
    floorPlan[2][1] = 1;
    
    //Xuất phát từ góc trên cùng bên trái (0,0)
    //Cửa thoát hiểm ở góc dưới cùng bên phải (4,4)

    //MODE 1: MANHATTAN HEURISTIC
    cout << "Mode 1 (Manhattan)" << endl;
    PathNode* pathT4_m1 = findEvacuationPath(floorPlan, fM, fN, 0, 0, 4, 4, t4WeightMatrix, 1);
    printPath(pathT4_m1);
    freePath(pathT4_m1);

    //MODE 2: CHEBYSHEV HEURISTIC
    cout <<"Mode 2 (Chebyshev)" << endl;
    PathNode* pathT4_m2 = findEvacuationPath(floorPlan, fM, fN, 0, 0, 4, 4, t4WeightMatrix, 2);
    printPath(pathT4_m2);
    freePath(pathT4_m2);
}