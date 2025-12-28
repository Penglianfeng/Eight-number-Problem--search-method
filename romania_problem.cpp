/**
 * 罗马尼亚问题求解程序
 * Romania Map Problem Solver
 * 
 * 实现算法 (Algorithms):
 *   - 贪婪最佳优先搜索 (Greedy Best-First Search)
 *   - A*算法 (A-Star Algorithm)
 * 
 * 问题描述：从Zerind到Bucharest的最短路径
 * 启发函数：各城市到Bucharest的直线距离
 * 
 * 编译命令: g++ -static -o romania romania_problem.cpp -std=c++11
 * 运行命令: ./romania (Linux) 或 romania.exe (Windows)
 */

#include <iostream>
#include <vector>
#include <queue>
#include <map>
#include <set>
#include <string>
#include <algorithm>
#include <iomanip>
#include <climits>

using namespace std;

// 城市枚举
enum City {
    Arad, Bucharest, Craiova, Dobreta, Eforie, Fagaras,
    Giurgiu, Hirsova, Iasi, Lugoj, Mehadia, Neamt,
    Oradea, Pitesti, RimnicuVilcea, Sibiu, Timisoara,
    Urziceni, Vaslui, Zerind
};

// 城市名称
const string cityNames[] = {
    "Arad", "Bucharest", "Craiova", "Dobreta", "Eforie", "Fagaras",
    "Giurgiu", "Hirsova", "Iasi", "Lugoj", "Mehadia", "Neamt",
    "Oradea", "Pitesti", "Rimnicu Vilcea", "Sibiu", "Timisoara",
    "Urziceni", "Vaslui", "Zerind"
};

// 到Bucharest的直线距离（启发式函数h(n)）
const int straightLineDistance[] = {
    366,  // Arad
    0,    // Bucharest
    160,  // Craiova
    242,  // Dobreta
    161,  // Eforie
    176,  // Fagaras
    77,   // Giurgiu
    151,  // Hirsova
    226,  // Iasi
    244,  // Lugoj
    241,  // Mehadia
    234,  // Neamt
    380,  // Oradea
    10,   // Pitesti
    193,  // Rimnicu Vilcea
    253,  // Sibiu
    329,  // Timisoara
    80,   // Urziceni
    199,  // Vaslui
    374   // Zerind
};

// 图的邻接表表示（道路连接和距离）
struct Edge {
    City to;
    int distance;
};

vector<Edge> graph[20];

// 初始化图
void initGraph() {
    // 清空图
    for (int i = 0; i < 20; i++) {
        graph[i].clear();
    }
    
    // 添加边（无向图，双向添加）
    auto addEdge = [](City a, City b, int dist) {
        graph[a].push_back({b, dist});
        graph[b].push_back({a, dist});
    };
    
    // 根据图添加所有边
    addEdge(Oradea, Zerind, 71);
    addEdge(Oradea, Sibiu, 151);
    addEdge(Zerind, Arad, 75);
    addEdge(Arad, Sibiu, 140);
    addEdge(Arad, Timisoara, 118);
    addEdge(Timisoara, Lugoj, 111);
    addEdge(Lugoj, Mehadia, 70);
    addEdge(Mehadia, Dobreta, 75);
    addEdge(Dobreta, Craiova, 120);
    addEdge(Craiova, RimnicuVilcea, 146);
    addEdge(Craiova, Pitesti, 138);
    addEdge(Sibiu, Fagaras, 99);
    addEdge(Sibiu, RimnicuVilcea, 80);
    addEdge(Fagaras, Bucharest, 211);
    addEdge(RimnicuVilcea, Pitesti, 97);
    addEdge(Pitesti, Bucharest, 101);
    addEdge(Bucharest, Giurgiu, 90);
    addEdge(Bucharest, Urziceni, 85);
    addEdge(Urziceni, Hirsova, 98);
    addEdge(Hirsova, Eforie, 86);
    addEdge(Urziceni, Vaslui, 142);
    addEdge(Vaslui, Iasi, 92);
    addEdge(Iasi, Neamt, 87);
}

// 状态结构体
struct State {
    City city;
    int g;  // 从起点到当前城市的实际距离
    int h;  // 启发式估计（直线距离）
    int f;  // f = g + h (A*) 或 f = h (贪婪)
    vector<City> path;  // 路径
    
    State() : city(Zerind), g(0), h(0), f(0) {}
    State(City c, int g_val, int h_val, int f_val, vector<City> p) 
        : city(c), g(g_val), h(h_val), f(f_val), path(p) {}
};

// 优先队列比较器
struct CompareState {
    bool operator()(const State& a, const State& b) {
        return a.f > b.f;  // 小顶堆
    }
};

// 打印路径
void printPath(const vector<City>& path, int totalCost) {
    cout << "路径: ";
    for (int i = 0; i < path.size(); i++) {
        cout << cityNames[path[i]];
        if (i < path.size() - 1) cout << " -> ";
    }
    cout << endl;
    cout << "总距离: " << totalCost << " km" << endl;
}

// ==================== 贪婪最佳优先搜索 ====================
struct GreedyResult {
    bool found;
    int expandedNodes;
    int totalCost;
    vector<City> path;
    vector<tuple<string, int, int>> expandHistory;  // 扩展节点历史 (城市名, h值, 当前路径代价)
};

GreedyResult greedySearch(City start, City goal) {
    GreedyResult result;
    result.found = false;
    result.expandedNodes = 0;
    result.totalCost = 0;
    
    priority_queue<State, vector<State>, CompareState> openList;
    set<City> closeSet;
    
    State initial;
    initial.city = start;
    initial.g = 0;
    initial.h = straightLineDistance[start];
    initial.f = initial.h;  // 贪婪搜索只使用h
    initial.path.push_back(start);
    
    openList.push(initial);
    
    cout << "\n【OPEN表和CLOSE表变化过程】" << endl;
    cout << string(80, '-') << endl;
    cout << left << setw(6) << "步骤" 
         << setw(20) << "扩展节点" 
         << setw(10) << "h(n)" 
         << setw(10) << "g(n)"
         << "OPEN表" << endl;
    cout << string(80, '-') << endl;
    
    int step = 0;
    
    while (!openList.empty()) {
        State current = openList.top();
        openList.pop();
        
        if (closeSet.count(current.city)) continue;
        closeSet.insert(current.city);
        result.expandedNodes++;
        step++;
        
        // 记录扩展历史
        result.expandHistory.push_back({cityNames[current.city], current.h, current.g});
        
        // 打印OPEN表状态
        cout << left << setw(6) << step 
             << setw(20) << cityNames[current.city]
             << setw(10) << current.h
             << setw(10) << current.g;
        
        // 显示OPEN表中的节点
        priority_queue<State, vector<State>, CompareState> tempOpen = openList;
        vector<pair<string, int>> openNodes;
        while (!tempOpen.empty()) {
            State s = tempOpen.top();
            tempOpen.pop();
            if (!closeSet.count(s.city)) {
                openNodes.push_back({cityNames[s.city], s.f});
            }
        }
        
        if (openNodes.empty()) {
            cout << "{}" << endl;
        } else {
            cout << "{";
            for (int i = 0; i < min((int)openNodes.size(), 5); i++) {
                if (i > 0) cout << ", ";
                cout << openNodes[i].first << "(" << openNodes[i].second << ")";
            }
            if (openNodes.size() > 5) cout << ", ...";
            cout << "}" << endl;
        }
        
        // 检查是否到达目标
        if (current.city == goal) {
            result.found = true;
            result.totalCost = current.g;
            result.path = current.path;
            return result;
        }
        
        // 扩展邻居
        for (const Edge& edge : graph[current.city]) {
            if (closeSet.count(edge.to)) continue;
            
            State next;
            next.city = edge.to;
            next.g = current.g + edge.distance;
            next.h = straightLineDistance[edge.to];
            next.f = next.h;  // 贪婪搜索只看h值
            next.path = current.path;
            next.path.push_back(edge.to);
            
            openList.push(next);
        }
    }
    
    return result;
}

// ==================== A*算法 ====================
struct AStarResult {
    bool found;
    int expandedNodes;
    int totalCost;
    vector<City> path;
    vector<tuple<string, int, int, int>> expandHistory;  // 扩展节点历史 (城市名, g值, h值, f值)
};

AStarResult astarSearch(City start, City goal) {
    AStarResult result;
    result.found = false;
    result.expandedNodes = 0;
    result.totalCost = 0;
    
    priority_queue<State, vector<State>, CompareState> openList;
    map<City, int> bestG;  // 记录到达每个城市的最小代价
    
    State initial;
    initial.city = start;
    initial.g = 0;
    initial.h = straightLineDistance[start];
    initial.f = initial.g + initial.h;
    initial.path.push_back(start);
    
    openList.push(initial);
    bestG[start] = 0;
    
    cout << "\n【OPEN表和CLOSE表变化过程】" << endl;
    cout << string(90, '-') << endl;
    cout << left << setw(6) << "步骤" 
         << setw(18) << "扩展节点" 
         << setw(8) << "g(n)" 
         << setw(8) << "h(n)"
         << setw(8) << "f(n)"
         << "OPEN表" << endl;
    cout << string(90, '-') << endl;
    
    int step = 0;
    set<City> closed;
    
    while (!openList.empty()) {
        State current = openList.top();
        openList.pop();
        
        // 如果已经有更好的路径到达这个城市，跳过
        if (closed.count(current.city)) continue;
        closed.insert(current.city);
        
        result.expandedNodes++;
        step++;
        
        // 记录扩展历史
        result.expandHistory.push_back({cityNames[current.city], current.g, current.h, current.f});
        
        // 打印当前状态
        cout << left << setw(6) << step 
             << setw(18) << cityNames[current.city]
             << setw(8) << current.g
             << setw(8) << current.h
             << setw(8) << current.f;
        
        // 显示OPEN表中的节点
        priority_queue<State, vector<State>, CompareState> tempOpen = openList;
        vector<pair<string, int>> openNodes;
        while (!tempOpen.empty()) {
            State s = tempOpen.top();
            tempOpen.pop();
            if (!closed.count(s.city)) {
                openNodes.push_back({cityNames[s.city], s.f});
            }
        }
        
        if (openNodes.empty()) {
            cout << "{}" << endl;
        } else {
            cout << "{";
            for (int i = 0; i < min((int)openNodes.size(), 5); i++) {
                if (i > 0) cout << ", ";
                cout << openNodes[i].first << "(" << openNodes[i].second << ")";
            }
            if (openNodes.size() > 5) cout << ", ...";
            cout << "}" << endl;
        }
        
        // 检查是否到达目标
        if (current.city == goal) {
            result.found = true;
            result.totalCost = current.g;
            result.path = current.path;
            return result;
        }
        
        // 扩展邻居
        for (const Edge& edge : graph[current.city]) {
            if (closed.count(edge.to)) continue;
            
            int newG = current.g + edge.distance;
            
            // 如果是新节点或找到更好的路径
            if (!bestG.count(edge.to) || newG < bestG[edge.to]) {
                bestG[edge.to] = newG;
                
                State next;
                next.city = edge.to;
                next.g = newG;
                next.h = straightLineDistance[edge.to];
                next.f = next.g + next.h;
                next.path = current.path;
                next.path.push_back(edge.to);
                
                openList.push(next);
            }
        }
    }
    
    return result;
}

// ==================== 自定义启发式函数 ====================
// 新的启发式函数：直线距离 + 道路弯曲系数
// 考虑到实际道路通常比直线距离长，我们可以用一个系数来调整
const double ROAD_FACTOR = 1.1;  // 道路弯曲系数

int customHeuristic(City city) {
    // 自定义启发式：直线距离 * 1.1（但不超过实际可能的最短路径）
    // 这仍然是可采纳的，因为实际道路距离通常 >= 直线距离
    // 我们这里使用直线距离的0.9倍，确保可采纳性
    return (int)(straightLineDistance[city] * 0.9);
}

AStarResult astarSearchCustom(City start, City goal) {
    AStarResult result;
    result.found = false;
    result.expandedNodes = 0;
    result.totalCost = 0;
    
    priority_queue<State, vector<State>, CompareState> openList;
    map<City, int> bestG;
    
    State initial;
    initial.city = start;
    initial.g = 0;
    initial.h = customHeuristic(start);
    initial.f = initial.g + initial.h;
    initial.path.push_back(start);
    
    openList.push(initial);
    bestG[start] = 0;
    
    set<City> closed;
    
    while (!openList.empty()) {
        State current = openList.top();
        openList.pop();
        
        if (closed.count(current.city)) continue;
        closed.insert(current.city);
        
        result.expandedNodes++;
        result.expandHistory.push_back({cityNames[current.city], current.g, current.h, current.f});
        
        if (current.city == goal) {
            result.found = true;
            result.totalCost = current.g;
            result.path = current.path;
            return result;
        }
        
        for (const Edge& edge : graph[current.city]) {
            if (closed.count(edge.to)) continue;
            
            int newG = current.g + edge.distance;
            
            if (!bestG.count(edge.to) || newG < bestG[edge.to]) {
                bestG[edge.to] = newG;
                
                State next;
                next.city = edge.to;
                next.g = newG;
                next.h = customHeuristic(edge.to);
                next.f = next.g + next.h;
                next.path = current.path;
                next.path.push_back(edge.to);
                
                openList.push(next);
            }
        }
    }
    
    return result;
}

// 主函数
int main() {
    initGraph();
    
    City start = Zerind;
    City goal = Bucharest;
    
    cout << "================================================" << endl;
    cout << "        罗马尼亚问题求解程序" << endl;
    cout << "================================================" << endl;
    cout << "\n起点: " << cityNames[start] << endl;
    cout << "终点: " << cityNames[goal] << endl;
    cout << "\n各城市到Bucharest的直线距离（启发函数h(n)）：" << endl;
    cout << string(40, '-') << endl;
    for (int i = 0; i < 20; i++) {
        cout << left << setw(20) << cityNames[i] << straightLineDistance[i] << " km" << endl;
    }
    
    // ==================== 1. 贪婪最佳优先搜索 ====================
    cout << "\n================================================" << endl;
    cout << "【1. 贪婪最佳优先搜索】" << endl;
    cout << "================================================" << endl;
    cout << "估价函数: f(n) = h(n) （只考虑直线距离）" << endl;
    
    GreedyResult greedyResult = greedySearch(start, goal);
    
    if (greedyResult.found) {
        cout << "\n✓ 找到路径！" << endl;
        cout << "扩展节点数: " << greedyResult.expandedNodes << endl;
        printPath(greedyResult.path, greedyResult.totalCost);
        
        cout << "\n【扩展节点序列及估价函数值】" << endl;
        cout << string(50, '-') << endl;
        cout << left << setw(6) << "序号" << setw(20) << "节点" << setw(10) << "h(n)" << "g(n)" << endl;
        cout << string(50, '-') << endl;
        for (int i = 0; i < greedyResult.expandHistory.size(); i++) {
            cout << left << setw(6) << (i + 1) 
                 << setw(20) << get<0>(greedyResult.expandHistory[i])
                 << setw(10) << get<1>(greedyResult.expandHistory[i])
                 << get<2>(greedyResult.expandHistory[i]) << endl;
        }
    } else {
        cout << "✗ 未找到路径" << endl;
    }
    
    // ==================== 2. A*算法 ====================
    cout << "\n================================================" << endl;
    cout << "【2. A*算法】" << endl;
    cout << "================================================" << endl;
    cout << "估价函数: f(n) = g(n) + h(n)" << endl;
    cout << "其中 g(n) 是从起点到n的实际代价，h(n) 是n到终点的直线距离" << endl;
    
    AStarResult astarResult = astarSearch(start, goal);
    
    if (astarResult.found) {
        cout << "\n✓ 找到最短路径！" << endl;
        cout << "扩展节点数: " << astarResult.expandedNodes << endl;
        printPath(astarResult.path, astarResult.totalCost);
        
        cout << "\n【扩展节点序列及估价函数值】" << endl;
        cout << string(60, '-') << endl;
        cout << left << setw(6) << "序号" << setw(18) << "节点" 
             << setw(10) << "g(n)" << setw(10) << "h(n)" << "f(n)" << endl;
        cout << string(60, '-') << endl;
        for (int i = 0; i < astarResult.expandHistory.size(); i++) {
            cout << left << setw(6) << (i + 1) 
                 << setw(18) << get<0>(astarResult.expandHistory[i])
                 << setw(10) << get<1>(astarResult.expandHistory[i])
                 << setw(10) << get<2>(astarResult.expandHistory[i])
                 << get<3>(astarResult.expandHistory[i]) << endl;
        }
    } else {
        cout << "✗ 未找到路径" << endl;
    }
    
    // ==================== 3. 自定义启发式函数 ====================
    cout << "\n================================================" << endl;
    cout << "【3. 自定义启发式函数（选做）】" << endl;
    cout << "================================================" << endl;
    cout << "自定义启发函数: h'(n) = 0.9 * h(n)" << endl;
    cout << "其中 h(n) 是直线距离" << endl;
    
    AStarResult customResult = astarSearchCustom(start, goal);
    
    if (customResult.found) {
        cout << "\n✓ 找到最短路径！" << endl;
        cout << "扩展节点数: " << customResult.expandedNodes << endl;
        printPath(customResult.path, customResult.totalCost);
    }
    
    // ==================== 算法比较 ====================
    cout << "\n================================================" << endl;
    cout << "【算法比较与分析】" << endl;
    cout << "================================================" << endl;
    
    cout << "\n1. 贪婪最佳优先搜索 vs A*算法：" << endl;
    cout << string(60, '-') << endl;
    cout << left << setw(25) << "指标" 
         << setw(18) << "贪婪搜索" 
         << setw(18) << "A*算法" << endl;
    cout << string(60, '-') << endl;
    cout << left << setw(25) << "扩展节点数" 
         << setw(18) << greedyResult.expandedNodes 
         << setw(18) << astarResult.expandedNodes << endl;
    cout << left << setw(25) << "路径总距离(km)" 
         << setw(18) << greedyResult.totalCost 
         << setw(18) << astarResult.totalCost << endl;
    cout << left << setw(25) << "是否最优解" 
         << setw(18) << (greedyResult.totalCost == astarResult.totalCost ? "是" : "否")
         << setw(18) << "是" << endl;
    
    cout << "\n2. 分析：" << endl;
    cout << "   - 贪婪搜索只考虑启发式函数h(n)，即到目标的直线距离" << endl;
    cout << "   - 贪婪搜索可能不会找到最优解，因为它忽略了已走过的代价g(n)" << endl;
    cout << "   - A*算法同时考虑g(n)和h(n)，保证找到最优解" << endl;
    cout << "   - 当h(n)是可采纳的（不会高估实际代价）时，A*一定找到最优解" << endl;
    
    cout << "\n3. 自定义启发式函数分析：" << endl;
    cout << "   - h'(n) = 0.9 * h(n)，其中h(n)是直线距离" << endl;
    cout << "   - 可采纳性: 由于直线距离 <= 实际道路距离，" << endl;
    cout << "     所以 0.9 * 直线距离 < 直线距离 <= 实际距离" << endl;
    cout << "     因此h'(n)是可采纳的" << endl;
    cout << "   - 优势: 由于h'(n) < h(n)，该启发函数更加保守" << endl;
    cout << "   - 劣势: 可能需要扩展更多节点，因为估计值更不准确" << endl;
    cout << "   - 与原启发函数比较: 原函数h(n)更具信息性，效率更高" << endl;
    
    return 0;
}
