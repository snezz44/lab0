#pragma once
#include <vector>
#include <string>
#include <random>       
#include "cvrp_structs.hpp"

enum class MutationType {
    Inversion,   
    Swap     
};
struct stop_GA {
    int max_generations;
    int patience;
};
struct GAParams {
    int    Tour;
    double Pm;
    double Px;
    bool   elite;
    MutationType mutation;
};
struct GenStats {
    int generation;
    double best;
    double mean;
    double worst;
    double std_dev;
};


double evaluate_distance(const VehiclesRoutes& ind, const cVRP& problem);

void evaluate_population(std::vector<VehiclesRoutes>& pop, const cVRP& problem);

const VehiclesRoutes& best_of(const std::vector<VehiclesRoutes>& pop);

bool should_stop(int gen, int stagnation, const stop_GA& stop);

std::vector<VehiclesRoutes> initialize_population_ga(const cVRP& problem, int population_size);

VehiclesRoutes run_ga(const cVRP& problem, int population_size, const stop_GA& stop, const GAParams& params);

int tournament_index(const std::vector<VehiclesRoutes>& pop, int k, std::mt19937& rng);

std::vector<int> extract_clients_seq(const VehiclesRoutes& ind, const cVRP& problem);

std::vector<int> ordered_crossover_OX(const std::vector<int>& A, const std::vector<int>& B, std::mt19937& rng);

void mutate_inversion(std::vector<int>& seq, std::mt19937& rng, double prob);

std::vector<Route> build_routes_from_seq(const std::vector<int>& seq, const cVRP& problem);

VehiclesRoutes create_child_OX(const VehiclesRoutes& p1, const VehiclesRoutes& p2, const cVRP& problem, std::mt19937& rng, double Px, double Pm);       

GenStats compute_stats_from_population(int generation,const std::vector<VehiclesRoutes>& population);

void append_stats_csv(const std::string& filename,const GenStats& s,char sep = ';');

bool two_opt_improve_route(Route& r, const cVRP& problem);

void opt2(VehiclesRoutes& ind, const cVRP& problem, int max_passes);

std::vector<Route> build_routes_from_seq_cheap_append(const std::vector<int>& seq, const cVRP& problem);

void soft_repair_last_relocate(VehiclesRoutes& ind, const cVRP& problem, int max_moves = 16);

VehiclesRoutes random_alg(const cVRP& problem, int trials);

