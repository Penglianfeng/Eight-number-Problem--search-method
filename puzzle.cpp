/**
 * 八数码问题求解程序
 * Eight Puzzle Problem Solver
 * 
 * 实现算法 (Algorithms): 
 *   - BFS (广度优先搜索 Breadth-First Search)
 *   - DFS (深度优先搜索 Depth-First Search)
 *   - A* (A星算法，启发式搜索)
 * 
 * 状态表示: 3x3二维数组，0表示空格
 * 目标状态: 数字1-8按顺时针排列，空格在中间
 *   1 2 3
 *   8   4
 *   7 6 5
 *
 * 编译命令: g++ -static -o puzzle puzzle.cpp -std=c++11
 * 运行命令: ./puzzle (Linux) 或 puzzle.exe (Windows)
 */

#include <iostream>
#include <vector>
#include <queue>
#include <stack>
#include <set>
#include <map>
#include <string>
#include <cmath>
#include <cstring>
#include <ctime>
#include <algorithm>
#include <iomanip>
#include <climits>

using namespace std;

const int N = 3;
const int dx[] = {-1, 1, 0, 0};
const int dy[] = {0, 0, -1, 1};
const char* dirName[] = {"Up", "Down", "Left", "Right"};

int goal[N][N] = {{1,2,3},{8,0,4},{7,6,5}};
int goalX[9], goalY[9];

struct Node {
    int board[N][N];
    int x, y;
    int g, h, f;
    vector<int> path;
    
    string key() const {
        string s;
        for(int i=0;i<N;i++)
            for(int j=0;j<N;j++)
                s += char('0'+board[i][j]);
        return s;
    }
    
    bool isGoal() const {
        for(int i=0;i<N;i++)
            for(int j=0;j<N;j++)
                if(board[i][j] != goal[i][j]) return false;
        return true;
    }
    
    void print() const {
        cout << "+---+---+---+\n";
        for(int i=0;i<N;i++){
            cout << "|";
            for(int j=0;j<N;j++){
                if(board[i][j]==0) cout << "   |";
                else cout << " " << board[i][j] << " |";
            }
            cout << "\n+---+---+---+\n";
        }
    }
};

void initGoal() {
    for(int i=0;i<N;i++)
        for(int j=0;j<N;j++)
            goalX[goal[i][j]]=i, goalY[goal[i][j]]=j;
}

int manhattan(const Node& n) {
    int d=0;
    for(int i=0;i<N;i++)
        for(int j=0;j<N;j++)
            if(n.board[i][j]!=0)
                d += abs(i-goalX[n.board[i][j]]) + abs(j-goalY[n.board[i][j]]);
    return d;
}

int misplaced(const Node& n) {
    int c=0;
    for(int i=0;i<N;i++)
        for(int j=0;j<N;j++)
            if(n.board[i][j]!=0 && n.board[i][j]!=goal[i][j]) c++;
    return c;
}

bool solvable(const Node& n) {
    int arr[9],k=0;
    for(int i=0;i<N;i++)
        for(int j=0;j<N;j++)
            arr[k++]=n.board[i][j];
    int inv1=0;
    for(int i=0;i<9;i++){
        if(arr[i]==0) continue;
        for(int j=i+1;j<9;j++){
            if(arr[j]==0) continue;
            if(arr[i]>arr[j]) inv1++;
        }
    }
    
    // Goal state inversion
    int garr[9],gk=0;
    for(int i=0;i<N;i++)
        for(int j=0;j<N;j++)
            garr[gk++]=goal[i][j];
    int inv2=0;
    for(int i=0;i<9;i++){
        if(garr[i]==0) continue;
        for(int j=i+1;j<9;j++){
            if(garr[j]==0) continue;
            if(garr[i]>garr[j]) inv2++;
        }
    }
    
    return (inv1%2)==(inv2%2);
}

Node move(const Node& n, int d) {
    Node m = n;
    int nx=n.x+dx[d], ny=n.y+dy[d];
    if(nx<0||nx>=N||ny<0||ny>=N){m.x=-1;return m;}
    swap(m.board[n.x][n.y], m.board[nx][ny]);
    m.x=nx; m.y=ny;
    m.g=n.g+1;
    m.path=n.path;
    m.path.push_back(d);
    return m;
}

// BFS
pair<bool,vector<int>> bfs(Node start, int& expanded) {
    if(start.isGoal()) return {true, {}};
    queue<Node> Q;
    set<string> visited;
    Q.push(start);
    expanded=0;
    while(!Q.empty()){
        Node cur = Q.front(); Q.pop();
        string k = cur.key();
        if(visited.count(k)) continue;
        visited.insert(k);
        expanded++;
        for(int d=0;d<4;d++){
            Node nxt = move(cur,d);
            if(nxt.x<0) continue;
            if(visited.count(nxt.key())) continue;
            if(nxt.isGoal()) return {true, nxt.path};
            Q.push(nxt);
        }
    }
    return {false, {}};
}

// DFS
pair<bool,vector<int>> dfs(Node start, int maxD, int& expanded) {
    if(start.isGoal()) return {true, {}};
    stack<Node> S;
    set<string> visited;
    S.push(start);
    expanded=0;
    while(!S.empty()){
        Node cur = S.top(); S.pop();
        string k = cur.key();
        if(visited.count(k)) continue;
        visited.insert(k);
        expanded++;
        if(cur.g>=maxD) continue;
        for(int d=3;d>=0;d--){
            Node nxt = move(cur,d);
            if(nxt.x<0) continue;
            if(visited.count(nxt.key())) continue;
            if(nxt.isGoal()) return {true, nxt.path};
            S.push(nxt);
        }
    }
    return {false, {}};
}

// A*
struct Cmp {
    bool operator()(const Node& a, const Node& b){ return a.f > b.f; }
};

pair<bool,vector<int>> astar(Node start, int hType, int& expanded) {
    if(start.isGoal()) return {true, {}};
    priority_queue<Node, vector<Node>, Cmp> PQ;
    map<string,int> best;
    start.g=0;
    start.h = (hType==1) ? manhattan(start) : misplaced(start);
    start.f = start.g + start.h;
    PQ.push(start);
    best[start.key()]=0;
    expanded=0;
    while(!PQ.empty()){
        Node cur = PQ.top(); PQ.pop();
        string k = cur.key();
        if(best.count(k) && best[k]<cur.g) continue;
        expanded++;
        if(cur.isGoal()) return {true, cur.path};
        for(int d=0;d<4;d++){
            Node nxt = move(cur,d);
            if(nxt.x<0) continue;
            nxt.h = (hType==1) ? manhattan(nxt) : misplaced(nxt);
            nxt.f = nxt.g + nxt.h;
            string nk = nxt.key();
            if(!best.count(nk) || best[nk]>nxt.g){
                best[nk]=nxt.g;
                PQ.push(nxt);
            }
        }
    }
    return {false, {}};
}

// Uniform Cost Search (一致代价搜索)
struct CmpG {
    bool operator()(const Node& a, const Node& b){ return a.g > b.g; }
};

pair<bool,vector<int>> uniformCostSearch(Node start, int& expanded) {
    if(start.isGoal()) return {true, {}};
    priority_queue<Node, vector<Node>, CmpG> PQ;
    map<string,int> best;
    start.g=0;
    PQ.push(start);
    best[start.key()]=0;
    expanded=0;
    while(!PQ.empty()){
        Node cur = PQ.top(); PQ.pop();
        string k = cur.key();
        if(best.count(k) && best[k]<cur.g) continue;
        expanded++;
        if(cur.isGoal()) return {true, cur.path};
        for(int d=0;d<4;d++){
            Node nxt = move(cur,d);
            if(nxt.x<0) continue;
            string nk = nxt.key();
            if(!best.count(nk) || best[nk]>nxt.g){
                best[nk]=nxt.g;
                PQ.push(nxt);
            }
        }
    }
    return {false, {}};
}

// Iterative Deepening DFS (迭代加深深度优先搜索)
bool depthLimitedSearch(Node cur, int limit, vector<int>& path, 
                        set<string>& visited, int& expanded) {
    if(cur.isGoal()) { path = cur.path; return true; }
    if(limit <= 0) return false;
    
    expanded++;
    visited.insert(cur.key());
    
    for(int d=0; d<4; d++){
        Node nxt = move(cur, d);
        if(nxt.x < 0 || visited.count(nxt.key())) continue;
        if(depthLimitedSearch(nxt, limit-1, path, visited, expanded))
            return true;
    }
    visited.erase(cur.key());
    return false;
}

pair<bool,vector<int>> iterativeDeepeningDFS(Node start, int& expanded) {
    expanded = 0;
    for(int depth = 0; depth <= 100; depth++){
        set<string> visited;
        vector<int> path;
        int depthExp = 0;
        if(depthLimitedSearch(start, depth, path, visited, depthExp)){
            expanded += depthExp;
            return {true, path};
        }
        expanded += depthExp;
    }
    return {false, {}};
}

// IDA* (迭代加深A*)
int idaSearch(Node& cur, int g, int bound, vector<int>& path, int& expanded) {
    int f = g + manhattan(cur);
    if(f > bound) return f;
    if(cur.isGoal()) { path = cur.path; return -1; }
    
    expanded++;
    int minBound = INT_MAX;
    
    for(int d=0; d<4; d++){
        Node nxt = move(cur, d);
        if(nxt.x < 0) continue;
        int result = idaSearch(nxt, g+1, bound, path, expanded);
        if(result == -1) return -1;
        minBound = min(minBound, result);
    }
    return minBound;
}

pair<bool,vector<int>> idaStar(Node start, int& expanded) {
    expanded = 0;
    int bound = manhattan(start);
    vector<int> path;
    
    while(true){
        int t = idaSearch(start, 0, bound, path, expanded);
        if(t == -1) return {true, path};
        if(t == INT_MAX) break;
        bound = t;
    }
    return {false, {}};
}

void printPath(Node start, vector<int>& path) {
    Node cur = start;
    cout << "Initial:\n"; cur.print();
    for(size_t i=0;i<path.size();i++){
        cout << "Step " << i+1 << ": " << dirName[path[i]] << "\n";
        cur = move(cur, path[i]);
        cur.print();
    }
}

int main() {
    initGoal();
    
    // Initial: 2 8 3 / 1 6 4 / 7 0 5
    Node start;
    start.board[0][0]=2;start.board[0][1]=8;start.board[0][2]=3;
    start.board[1][0]=1;start.board[1][1]=6;start.board[1][2]=4;
    start.board[2][0]=7;start.board[2][1]=0;start.board[2][2]=5;
    start.x=2;start.y=1;start.g=0;
    
    cout << "========================================\n";
    cout << "     Eight Puzzle Problem Solver\n";
    cout << "========================================\n\n";
    
    cout << "Initial State:\n"; start.print();
    cout << "\nGoal State:\n";
    Node g; memcpy(g.board, goal, sizeof(goal));
    g.print();
    
    if(!solvable(start)){
        cout << "\nThis puzzle is unsolvable!\n";
        return 0;
    }
    cout << "\nPuzzle is solvable.\n";
    
    int exp;
    vector<int> path;
    bool found;
    
    // 1. BFS
    cout << "\n========================================\n";
    cout << "[1. BFS - Breadth First Search]\n";
    cout << "========================================\n";
    auto r1 = bfs(start, exp);
    if(r1.first){
        cout << "Found! Expanded: " << exp << ", Steps: " << r1.second.size() << "\n";
        cout << "Path: ";
        for(size_t i=0;i<r1.second.size();i++){
            cout << dirName[r1.second[i]];
            if(i<r1.second.size()-1) cout << " -> ";
        }
        cout << "\n";
        printPath(start, r1.second);
    }
    
    // 2. DFS
    cout << "\n========================================\n";
    cout << "[2. DFS - Depth First Search]\n";
    cout << "========================================\n";
    auto r2 = dfs(start, 50, exp);
    if(r2.first){
        cout << "Found! Expanded: " << exp << ", Steps: " << r2.second.size() << "\n";
        cout << "Path: ";
        for(size_t i=0;i<r2.second.size();i++){
            cout << dirName[r2.second[i]];
            if(i<r2.second.size()-1) cout << " -> ";
        }
        cout << "\n";
    } else {
        cout << "Not found within depth limit.\n";
    }
    
    // 3. A* Manhattan
    cout << "\n========================================\n";
    cout << "[3. A* - Manhattan Distance]\n";
    cout << "========================================\n";
    auto r3 = astar(start, 1, exp);
    if(r3.first){
        cout << "Found! Expanded: " << exp << ", Steps: " << r3.second.size() << "\n";
        cout << "Path: ";
        for(size_t i=0;i<r3.second.size();i++){
            cout << dirName[r3.second[i]];
            if(i<r3.second.size()-1) cout << " -> ";
        }
        cout << "\n";
        printPath(start, r3.second);
    }
    
    // 4. A* Misplaced
    cout << "\n========================================\n";
    cout << "[4. A* - Misplaced Tiles]\n";
    cout << "========================================\n";
    auto r4 = astar(start, 2, exp);
    if(r4.first){
        cout << "Found! Expanded: " << exp << ", Steps: " << r4.second.size() << "\n";
        cout << "Path: ";
        for(size_t i=0;i<r4.second.size();i++){
            cout << dirName[r4.second[i]];
            if(i<r4.second.size()-1) cout << " -> ";
        }
        cout << "\n";
    }
    
    // 5. Uniform Cost Search
    cout << "\n========================================\n";
    cout << "[5. UCS - Uniform Cost Search]\n";
    cout << "========================================\n";
    auto r5 = uniformCostSearch(start, exp);
    if(r5.first){
        cout << "Found! Expanded: " << exp << ", Steps: " << r5.second.size() << "\n";
        cout << "Path: ";
        for(size_t i=0;i<r5.second.size();i++){
            cout << dirName[r5.second[i]];
            if(i<r5.second.size()-1) cout << " -> ";
        }
        cout << "\n";
    }
    
    // 6. IDDFS
    cout << "\n========================================\n";
    cout << "[6. IDDFS - Iterative Deepening DFS]\n";
    cout << "========================================\n";
    auto r6 = iterativeDeepeningDFS(start, exp);
    if(r6.first){
        cout << "Found! Expanded: " << exp << ", Steps: " << r6.second.size() << "\n";
        cout << "Path: ";
        for(size_t i=0;i<r6.second.size();i++){
            cout << dirName[r6.second[i]];
            if(i<r6.second.size()-1) cout << " -> ";
        }
        cout << "\n";
    }
    
    // 7. IDA*
    cout << "\n========================================\n";
    cout << "[7. IDA* - Iterative Deepening A*]\n";
    cout << "========================================\n";
    auto r7 = idaStar(start, exp);
    if(r7.first){
        cout << "Found! Expanded: " << exp << ", Steps: " << r7.second.size() << "\n";
        cout << "Path: ";
        for(size_t i=0;i<r7.second.size();i++){
            cout << dirName[r7.second[i]];
            if(i<r7.second.size()-1) cout << " -> ";
        }
        cout << "\n";
    }
    
    // Summary
    cout << "\n========================================\n";
    cout << "       PERFORMANCE SUMMARY\n";
    cout << "========================================\n";
    cout << "Algorithm           Expanded  Steps  Optimal  Space\n";
    cout << "---------------------------------------------------\n";
    
    int e1,e2,e3,e4,e5,e6,e7;
    bfs(start,e1); dfs(start,50,e2); astar(start,1,e3); astar(start,2,e4);
    uniformCostSearch(start,e5); iterativeDeepeningDFS(start,e6); idaStar(start,e7);
    
    cout << "BFS                 " << setw(4) << e1 << "      " << r1.second.size() << "      Yes      O(b^d)\n";
    cout << "DFS                 " << setw(4) << e2 << "      " << r2.second.size() << "      No       O(bd)\n";
    cout << "A*(Manhattan)       " << setw(4) << e3 << "      " << r3.second.size() << "      Yes      O(b^d)\n";
    cout << "A*(Misplaced)       " << setw(4) << e4 << "      " << r4.second.size() << "      Yes      O(b^d)\n";
    cout << "Uniform Cost        " << setw(4) << e5 << "      " << r5.second.size() << "      Yes      O(b^d)\n";
    cout << "IDDFS               " << setw(4) << e6 << "      " << r6.second.size() << "      Yes      O(bd)\n";
    cout << "IDA*                " << setw(4) << e7 << "      " << r7.second.size() << "      Yes      O(bd)\n";
    
    cout << "\n========================================\n";
    cout << "     ALGORITHM ANALYSIS\n";
    cout << "========================================\n";
    cout << "Uninformed Search: BFS, DFS, UCS, IDDFS\n";
    cout << "  - No heuristic information used\n";
    cout << "  - BFS/UCS/IDDFS guarantee optimal\n";
    cout << "\nInformed Search: A*, IDA*\n";
    cout << "  - Use heuristic to guide search\n";
    cout << "  - More efficient with good heuristic\n";
    cout << "\nSpace Complexity:\n";
    cout << "  - BFS/UCS/A*: O(b^d) - stores all nodes\n";
    cout << "  - DFS/IDDFS/IDA*: O(bd) - linear space\n";
    
    return 0;
}
