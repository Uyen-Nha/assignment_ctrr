#include "Algo.h"

using namespace std;
//Struct nội bộ 
struct AStarNode{
    int id; //định danh của nút
    int x, y; //tọa độ dùng cho task 2, 3, 4
    double f, g, h;
    int parentId; //chỉ số của nút cha
};
//Hàm truy vết để xây dựng Linked list PathNode
PathNode* rebuildPath(const vector<AStarNode>& closedList, int goalId, int startId) {
    PathNode* head = nullptr;
    int currentId = goalId;
    //Tìm g của node đích trước để làm mốc tổng chi phí
    double totalCost = 0.0;
    for(const auto& node : closedList){
        if(node.id == goalId){
            totalCost = node.g;
            break;
        }
    }
    //Truy vết ngược và tính toán f, h
    while (currentId != -1){
        int foundIdx = -1;
        for(int i=0; i<(int)closedList.size(); i++){
            if(closedList[i].id == currentId){
                foundIdx = i;
                break;
            }
        }  
        if(foundIdx == -1) break;

        AStarNode curr = closedList[foundIdx];
        double actual_g = curr.g;
        double actual_h = totalCost - actual_g;
        double actual_f = actual_g + actual_h;
        PathNode* newNode = new PathNode(to_string(curr.id), actual_f, actual_g, actual_h);
        newNode->next = head;
        head = newNode;

        if(currentId == startId){
            break;
        }
        currentId = curr.parentId;
    }
    return head;
}
//Task 1
PathNode* findSocialPath(double adjMatrix[100][100], int startPerson, int goalPerson){
    vector <AStarNode> openSet; //danh sách người chưa duyệt qua
    vector <AStarNode> closedSet; //danh sách người đã duyệt qua
    //Nút gốc
    openSet.push_back({startPerson, -1, -1, 0.0, 0.0, 0.0, -1});

    while(!openSet.empty()){
        //tìm nút có f nhỏ nhất trong openSet
        int bestIdx = 0;
        for(int i=1; i< (int)openSet.size(); i++){
            if(openSet[i].f < openSet[bestIdx].f)
                bestIdx = i;
        }
        AStarNode current = openSet[bestIdx];
        //xóa ra khỏi openSet
        openSet.erase(openSet.begin() + bestIdx);
        //thêm vào closedSet
        closedSet.push_back(current);

        if(current.id == goalPerson){
            return rebuildPath(closedSet, goalPerson, startPerson);
        }
        //duyệt các láng giềng
        for(int neighbor = 0 ; neighbor<100; neighbor++){
            if(adjMatrix[current.id][neighbor]>0){//có kết nối
                double weight = adjMatrix[current.id][neighbor];
                double g_new = current.g + weight;
                double h_new = 0;
                double f_new = g_new + h_new;
                //kiểm tra láng giềng có nằm trong closedSet chưa
                bool inClosed = false;
                for(const auto& node : closedSet){
                    if(node.id == neighbor){
                        inClosed = true;
                        break;
                    }
                }
                if(inClosed) continue;
                //kiểm tra trong openSet
                bool inOpen = false;
                for(auto& node : openSet){
                    if(node.id == neighbor){
                        inOpen = true;
                        if(g_new < node.g){ //có đường đi tối ưu hơn
                            node.g = g_new;
                            node.f = f_new;
                            node.parentId = current.id;
                        }
                        break;
                    }
                }
                if(!inOpen){ //nút mới
                    openSet.push_back({neighbor, -1, -1, f_new, g_new, h_new, current.id});
                }   
            }
        }
    }
    return nullptr;
}
//Task 2
double getHeuristicT2(int x1, int y1, int x2, int y2, int mode){
    double dx = abs(x1-x2);
    double dy = abs(y1-y2);
    if(mode == 1) return dx + dy;                      //Manhattan
    if(mode == 3) return max(dx, dy);                  //Chebyshev
    if(mode == 2) return sqrt(dx*dx + dy*dy);          //Euclidean
    
    return 0.0;
}
PathNode* rebuildDronePath(const vector<AStarNode>& closedList, int goalId, int startId, int coords[100][2]){
    PathNode* head = nullptr;
    int currentId = goalId;

    while(currentId != -1){
        int foundIdx = -1;
        for(int i = (int)closedList.size()-1; i>=0; i--){
            if(closedList[i].id == currentId){
                foundIdx = i;
                break;
            }
        }
        if(foundIdx == -1) break;
        AStarNode curr = closedList[foundIdx];

        string nodeName = "(" + to_string(coords[curr.id][0]) +","+ to_string(coords[curr.id][1]) + ")";

        PathNode* newNode = new PathNode(nodeName, curr.f, curr.g, curr.h);
        newNode->next = head;
        head = newNode;

        if(currentId == startId) break;
        currentId = curr.parentId;

    }
    return head;
}
PathNode* findDronePath(double weightMatrix[100][100], int coords[100][2], int startPoint, int  goalPoint, int mode){
    vector <AStarNode> openSet;
    vector <AStarNode> closedSet;
    double h_start = getHeuristicT2(coords[startPoint][0], coords[startPoint][1], coords[goalPoint][0], 
        coords[goalPoint][1], mode);
    openSet.push_back({startPoint, coords[startPoint][0], coords[startPoint][1], h_start, 0.0, h_start, -1});

    while(!openSet.empty()){
        int bestIdx = 0;
        for(int i=1; i<(int)openSet.size(); i++){
            if(openSet[i].f < openSet[bestIdx].f){
                bestIdx = i;
            }
            else if(abs(openSet[i].f - openSet[bestIdx].f) < 1e-6){
                if(openSet[i].h < openSet[bestIdx].h){
                    bestIdx = i;
                }
            }
        }
        AStarNode current = openSet[bestIdx];
        openSet.erase(openSet.begin() + bestIdx);
        closedSet.push_back(current);
        
        if(current.id == goalPoint){
            return rebuildDronePath(closedSet, goalPoint, startPoint, coords);
        }
        
        for(int neighbor = 0; neighbor<100; neighbor++){
            if(weightMatrix[current.id][neighbor]>0){
                double g_new = current.g + weightMatrix[current.id][neighbor];
                double h_new = getHeuristicT2(coords[neighbor][0], coords[neighbor][1], coords[goalPoint][0],
                coords[goalPoint][1], mode);
                double f_new = g_new + h_new;

                bool inClosed = false;
                for( auto& node : closedSet){
                    if(node.id == neighbor){
                        inClosed = true;
                        if(g_new < node.g){
                            node.g = g_new;
                            node.f = f_new;
                            node.h = h_new;
                            node.parentId = current.id;
                        }
                        break;
                    }
                }

                bool inOpen = false;
                for(auto& node : openSet){
                    if(node.id == neighbor){
                        inOpen = true;
                        if(g_new < node.g){
                            node.g = g_new;
                            node.f = f_new;
                            node.h = h_new;
                            node.parentId = current.id;
                        }
                        break;
                    }
                }
                if(!inOpen && !inClosed){
                    openSet.push_back({neighbor, coords[neighbor][0], coords[neighbor][1], f_new, g_new, h_new,
                    current.id});
                }
            }
        }
    }
    return nullptr;
}
//Task 3
int dx[8] = {-1, 1, 0, 0, -1, -1, 1, 1};
int dy[8] = {0, 0, -1, 1, -1, 1, -1, 1};
string dirNames[8] = {"Up", "Down", "Left", "Right", "Up-Left", "Up-Right", "Down-Left", "Down-Right"};
double moveCosts[8] = {1.0, 1.0, 1.0, 1.0, 1.5, 1.5, 1.5, 1.5};
PathNode* rebuildWarehousePath(const vector<AStarNode>& closedSet, int goalId){
    PathNode* head = nullptr;
    int currentIdx = (int)closedSet.size() - 1;
    while(currentIdx >= 0 && closedSet[currentIdx].id != goalId){
        currentIdx--;
    }
    
    if(currentIdx == -1) return nullptr;

    int currentId = goalId;
    int currentParrentId = closedSet[currentIdx].parentId;

    while(currentParrentId != -1){
        AStarNode curr;
        AStarNode parentNode;
        bool foundCurr = false, foundParent = false;

        for(const auto& node : closedSet){
            if(node.id == currentId){
                curr = node; 
                foundCurr = true;
            }
            if(node.id == currentParrentId){
                parentNode = node;
                foundParent = true;
            }
            if(foundCurr && foundParent) break;
        }
        string nodeName = "";
        int stepX = curr.x - parentNode.x;
        int stepY = curr.y - parentNode.y;
        //lấy hướng đi làm tên
        for(int i=0; i<8; i++){
            if(dx[i] == stepX && dy[i] == stepY){
                nodeName = dirNames[i];
                break;
            }
        }
        //tạo node mới cho danh sách liên kết kết quả
        PathNode* newNode = new PathNode(nodeName, curr.f, curr.g, curr.h);
        newNode->next = head;
        head = newNode;

        currentId = parentNode.id;
        currentParrentId = parentNode.parentId;
    }
    return head;
}
PathNode* findWarehousePath(int warehouse[100][100], int m, int n, int startX, int startY, int goalX, int goalY, int mode){
    vector <AStarNode> openSet;
    vector <AStarNode> closedSet;

    //chuyển tọa độ 2D thành 1D
    int startId = startX*n + startY;
    int goalId = goalX*n + goalY;
    double h_start;
    if(mode ==1)
        h_start = abs(startX - goalX) + abs(startY - goalY);
    else {
        h_start = max(abs(startX - goalX), abs(startY - goalY));
    }
    openSet.push_back({startId, startX, startY, h_start, 0.0, h_start, -1});

    while(!openSet.empty()){
        int bestIdx = 0;
        for (int i=1; i<(int)openSet.size(); i++){
            if(openSet[i].f < openSet[bestIdx].f){
                bestIdx = i;
            }
            else if(abs(openSet[i].f - openSet[bestIdx].f) < 1e-6){
                if(openSet[i].h < openSet[bestIdx].h){
                    bestIdx = i;
                }
            }
        }
        AStarNode current = openSet[bestIdx];
        openSet.erase(openSet.begin() + bestIdx);
        closedSet.push_back(current);
        
        if(current.id == goalId){
            return rebuildWarehousePath(closedSet, goalId);
        }
        //khám phá 8 hướng xung quanh
        for(int i=0; i<8; i++){
            int nx = current.x + dx[i];
            int ny = current.y + dy[i];
            //kiểm tra biên và chướng ngại vật, nếu warehouse = 1 là có vật cản
            if(nx>=0 && nx<m && ny>=0 && ny<n && warehouse[nx][ny]==0){
                int neighborId = nx*n + ny;
                double g_new = current.g + moveCosts[i];
                double h_new;
                if(mode ==1)
                    h_new = abs(nx-goalX) + abs(ny-goalY);
                else 
                    h_new = max(abs(nx-goalX), abs(ny-goalY));
                double f_new = g_new + h_new;

                bool inClosed = false;
                for(const auto& node : closedSet){
                    if(node.id == neighborId){
                        inClosed = true;
                        break;
                    }
                }
                if(inClosed) continue;
                bool inOpen = false;
                for(auto& node : openSet){
                    if(node.id == neighborId){
                        inOpen = true;
                        if(g_new < node.g){
                            node.g = g_new;
                            node.f = f_new;
                            node.parentId = current.id;
                        }
                        break;
                    }
                }
                if(!inOpen){
                    openSet.push_back({neighborId, nx, ny, f_new, g_new, h_new, current.id});
                }
            }
        }
    }
    return nullptr;
}
//Task 4
PathNode* rebuildEvacuationPath(const vector<AStarNode>& closedSet, int goalId){
    PathNode* head = nullptr;

    int currentIdx = (int)closedSet.size() - 1;
    while(currentIdx >= 0 && closedSet[currentIdx].id != goalId){
        currentIdx--;
    }
    if(currentIdx == -1) return nullptr;
    int startId = -1;
    for(const auto& node : closedSet){
        if(node.parentId == -1){
            startId = node.id;
            break;
        }
    } 

    int currentId = goalId;
    int currentParentId = closedSet[currentIdx].parentId;

    while (currentParentId != -1){
        AStarNode curr;
        bool foundCurr = false;

        for(const auto& node : closedSet){
            if(node.id == currentId){
                curr = node;
                foundCurr = true;
                break;
            }
        }
        if(!foundCurr) break;

        string nodeName = "(" + to_string(curr.x) +", " + to_string(curr.y) +")";
        PathNode* newNode = new PathNode(nodeName, curr.f, curr.g, curr.h);
        newNode->next = head;
        head = newNode;

        int nextParentId = -1;
        for(const auto& node : closedSet){
            if(node.id == currentParentId){
                nextParentId = node.parentId;
                break;
            }
        }
        currentId = currentParentId;
        currentParentId = nextParentId;
    }

    if(startId != -1){
        for(const auto& node : closedSet){
            if(node.id == startId){
                string nodeName = "(" + to_string(node.x) + ", " + to_string(node.y) + ")";
                PathNode* startNode = new PathNode(nodeName, node.f, node.g, node.h);
                startNode->next = head;
                head = startNode;
                break;
            }
        }
    }
    return head;
}
PathNode* findEvacuationPath(int floorPlan[100][100], int m, int n, int startX, int startY, int exitX, int exitY, 
double weightMatrix[100][100], int mode){
    int totalnodes = m*n;
    //Reset
    int limitNodes = min(totalnodes, 100);
    for(int i=0; i<limitNodes; i++){
        for(int j=0; j<limitNodes; j++){
            weightMatrix[i][j] = 0.0;
        }
    }
    //chuyển qua ma trận kề
    for(int x=0; x<m; x++){
        for(int y=0; y<n; y++){
            if(floorPlan[x][y] == 1) continue;
            int u = x*n + y;
            if(u >= 100) continue;
            for(int i=0; i<8; i++){
                int nx = x + dx[i];
                int ny = y + dy[i];
                if(nx>=0 && nx<m && ny>=0 && ny<n && floorPlan[nx][ny]==0){
                    int v = nx*n + ny;
                    if(v < 100)
                        weightMatrix[u][v] = moveCosts[i];
                }
            }
        }
    }
    //áp dụng giải thuật A*
    vector <AStarNode> openSet;
    vector <AStarNode> closedSet;

    int startId = startX*n + startY;
    int goalId = exitX*n + exitY;
    double h_start;
    if(mode == 1){
        h_start = abs(startX-exitX) + abs(startY-exitY);
    } else{
        h_start = max(abs(startX-exitX), abs(startY-exitY));
    }
    openSet.push_back({startId, startX, startY, h_start, 0.0, h_start, -1});
    
    while(!openSet.empty()){
        int bestIdx = 0;
        for(int i=1; i<(int)openSet.size(); i++){
            if(openSet[i].f < openSet[bestIdx].f) bestIdx = i;
            else if(abs(openSet[i].f - openSet[bestIdx].f) < 1e-6){
                if(openSet[i].h < openSet[bestIdx].h){
                    bestIdx = i;
                }
            }
        }
        AStarNode current = openSet[bestIdx];
        openSet.erase(openSet.begin() + bestIdx);
        closedSet.push_back(current);

        if(current.id == goalId){
            return rebuildEvacuationPath(closedSet, goalId);
        }
 
        for(int neighborId=0; neighborId<limitNodes; neighborId++){
            if(weightMatrix[current.id][neighborId] > 0.0){
                double g_new = current.g + weightMatrix[current.id][neighborId];
                double h_new;
                int nx = neighborId /n;
                int ny = neighborId %n;
                if(mode == 1) h_new = abs(nx-exitX) + abs(ny-exitY);
                else h_new = max(abs(nx-exitX), abs(ny-exitY));
                double f_new = g_new + h_new;

                bool inClosed = false;
                for(const auto& node : closedSet){
                    if(node.id == neighborId){
                        inClosed = true;
                        break;
                    }
                }
                if(inClosed) continue;

                bool inOpen = false;
                for(auto& node : openSet){
                    if(node.id == neighborId){
                        inOpen = true;
                        if(g_new < node.g){
                            node.g = g_new;
                            node.h = h_new;
                            node.f = f_new;
                            node.parentId = current.id;
                        }
                        break;
                    }
                }
                if(!inOpen){
                    openSet.push_back({neighborId, nx, ny, f_new, g_new, h_new, current.id});
                }
            }
        }
    }
    return nullptr;
}