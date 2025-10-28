#pragma once
#include <vector>
#include <string>
#include <cmath>
using namespace std;


struct Node {
    int id;
    double x, y; //współrzędne
    int demand; //zapotrzebowanie
};
struct Route {
    vector<int> nodes; // kolejność odwiedzanych wierzchołków
    int load=0;               // sumaryczne zapotrzebowanie w trasie
};
struct VehiclesRoutes {
    vector<Route> routes; // trasy dla wszystkich pojazdów
    double fitness;            // całkowita długość tras
};
struct cVRP {
    string name;
    int capacity; //pojemnosc
    int vehicles_amount; // ile pojazdow
    int depot; //magazyn
    vector<Node> nodes;
    vector<vector<double>> distance_matrix; //matryca dystansow

    void create_distance_matrix() {
        int n = nodes.size();
        distance_matrix.resize(n, vector<double>(n, 0.0));
        for (int i = 0; i < n; i++) {
            for (int j = i; j < n; j++) {
                double dx = nodes[i].x - nodes[j].x;
                double dy = nodes[i].y - nodes[j].y;
                double dist = sqrt(dx*dx + dy*dy);
                distance_matrix[i][j] = dist;
                distance_matrix[j][i] = dist;
            }
        }
    }
};