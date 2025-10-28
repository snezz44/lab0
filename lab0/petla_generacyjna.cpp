#include "petla_generacyjna.hpp"
#include <algorithm>
#include <limits>
#include <iomanip>
#include <iostream>
#include <algorithm>
#include <random>
#include <unordered_set>
#include <fstream>
#include <filesystem>
#include <random> 
#include <numeric>
using std::vector;
using namespace std;
using std::string;

const double PENALTY_FACTOR = 10.0;

double evaluate_distance(const VehiclesRoutes& ind, const cVRP& problem) {
    double total_distance = 0.0;
    double total_overload = 0.0;
    // dystans
    for (const auto& r : ind.routes) {
        for (size_t i = 0; i + 1 < r.nodes.size(); i++) {
            total_distance += problem.distance_matrix[r.nodes[i]][r.nodes[i+1]];
        }
        if (r.load > problem.capacity) {
            total_overload += (r.load - problem.capacity);
        }
    }
    return total_distance + PENALTY_FACTOR * total_overload;
}

void evaluate_population(vector<VehiclesRoutes>&population, const cVRP& problem) {
    for (auto& ind :population) {
        ind.fitness = evaluate_distance(ind, problem);
    }
}

const VehiclesRoutes& best_of(const vector<VehiclesRoutes>&population) {
    return *min_element(population.begin(),population.end(),
        [](const VehiclesRoutes& a, const VehiclesRoutes& b){
            return a.fitness < b.fitness;
        });
}

bool should_stop(int gen, int stagnation, const stop_GA& stop) {
    if (gen >= stop.max_generations) return true;
    if (stagnation >= stop.patience)  return true;
    return false;
}

void mutate_swap(std::vector<int>& seq, std::mt19937& rng, double prob) {
    const int n = (int)seq.size();
    if (n < 2) return;

    std::bernoulli_distribution mutate(prob);
    std::uniform_int_distribution<int> pick(0, n - 1);

    for (int i = 0; i < n; ++i) {
        if (mutate(rng)) {
            int j = pick(rng);
            if (j == i) j = (j + 1) % n; // unikamy braku zmiany
            std::swap(seq[i], seq[j]);
        }
    }
}
void mutate_inversion(std::vector<int>& seq, std::mt19937& rng, double prob) {
    const int n = (int)seq.size();
    if (n < 2) return;

    std::bernoulli_distribution mutate(prob);
    if (!mutate(rng)) return;

    std::uniform_int_distribution<int> cut(0, n - 1);
    int i = cut(rng), j = cut(rng);
    if (i > j) std::swap(i, j);
    if (i == j) {
        j = (j + 1) % n;
        if (i > j) std::swap(i, j);
    }
    std::reverse(seq.begin() + i, seq.begin() + j + 1);
}

vector<VehiclesRoutes> initialize_population_ga(const cVRP& problem, int population_size) {
//przekazuje capacity, node, demand i distance_matrix
    vector<VehiclesRoutes> population;
    //seed + generator na podstawie tego seedu
    random_device rd;
    mt19937 g(rd()); 

    for (int p = 0; p < population_size; p++) {
        vector<int> clients;
        clients.reserve(problem.nodes.size() - 1);//-1 bo depot!!!!
        for (size_t i = 0; i < problem.nodes.size(); i++) {
            if ((int)i == problem.depot) continue;  
            clients.push_back((int)i);               
        }
        shuffle(clients.begin(), clients.end(), g);
        vector<Route> routes(problem.vehicles_amount);

        int vehicle = 0;
        for (int clientId : clients) {
            int demand = problem.nodes[clientId].demand;
            //cout << demand <<endl;
            if (routes[vehicle].load + demand <= problem.capacity) {
                routes[vehicle].nodes.push_back(clientId);
                routes[vehicle].load += demand;
            } else {
                if (vehicle + 1 < problem.vehicles_amount) {
                    vehicle++;
                    routes[vehicle].nodes.push_back(clientId);
                    routes[vehicle].load = demand;
                } else {
                    //przekraczanie cap 
                    routes[vehicle].nodes.push_back(clientId);
                    routes[vehicle].load += demand;
                }
            }
        }
        for (auto &r : routes) {
            if (!r.nodes.empty()) {
                r.nodes.insert(r.nodes.begin(), problem.depot);
                r.nodes.push_back(problem.depot);
            }
        }
        VehiclesRoutes indiv;
        indiv.routes = move(routes);
        indiv.fitness = evaluate_distance(indiv, problem);
        //cout<<indiv.fitness<<endl;
        population.push_back(move(indiv));
    }
    return population;
}
//przebieg ga + poszczególne etapy
VehiclesRoutes run_ga(const cVRP& problem, const int population_size,const stop_GA& stop,const GAParams& params){
    mt19937 rng(random_device{}());
    //lambda turniej
   auto tournament_index = [&](const vector<VehiclesRoutes>& pop, int k) -> int {
    const int n = (int)pop.size();
    k = min(k, n);

    static vector<int> idx;
    idx.resize(n);
    iota(idx.begin(), idx.end(), 0);

    for (int i = 0; i < k; i++) {
        uniform_int_distribution<int> pick(i, n - 1);
        int j = pick(rng);
        swap(idx[i], idx[j]);
    }

    int best = idx[0];
    for (int t = 1; t < k; t++) {
        if (pop[idx[t]].fitness < pop[best].fitness) best = idx[t];
    }
    return best;
};
    //lambda wypakowanie
    auto extract_clients_seq = [&](const VehiclesRoutes& ind) -> vector<int> {
        vector<int> seq;
        seq.reserve(problem.nodes.size() - 1);
        for (const auto& r : ind.routes) {
            for (int v : r.nodes) {
                if (v == problem.depot) continue;
                seq.push_back(v);
            }
        }
        return seq;//kolejność bez depot
    };
    //lambda OX
    auto ordered_crossover_OX = [&](const vector<int>& A,
                                    const vector<int>& B) -> vector<int> {
        const int n = (int)A.size();
        if (n == 0) return {};
        uniform_int_distribution<int> cut(0, n - 1);
        int i = cut(rng), j = cut(rng);
        if (i > j) swap(i, j);

        vector<int> child(n, -1);
        unordered_set<int> in_child;

        for (int k = i; k <= j; k++) {
            child[k] = A[k];
            in_child.insert(A[k]);
        }
            int pos = 0;                   
        for (int k = 0; k < n; k++) {   
            int b = B[k];
            if (in_child.count(b)) continue;      
            while (child[pos] != -1)              
                pos = (pos + 1) % n;
            child[pos] = b;
        }

        return child;
    };
//lambda nowe dziecko
auto create_child_OX = [&](const VehiclesRoutes& p1,const VehiclesRoutes& p2,double Px,double Pm) -> VehiclesRoutes{
    vector<int> C;

    if (uniform_real_distribution<double>(0.0,1.0)(rng) < Px) {
        vector<int> A = extract_clients_seq(p1);
        vector<int> B = extract_clients_seq(p2);
        C = ordered_crossover_OX(A, B);
   } else {
        const VehiclesRoutes& parent = (uniform_real_distribution<double>(0.0,1.0)(rng) < 0.5) ? p1 : p2;
        C = extract_clients_seq(parent);
    }
        switch (params.mutation) {
            case MutationType::Swap:
                mutate_swap(C, rng, Pm);
                break;
            case MutationType::Inversion:
            default:
                mutate_inversion(C, rng, Pm);
                break;
        }
//lambdy korekty przeliczania
auto compute_load = [&](const auto& route) -> double {
    double load = 0.0;
    for (int v : route.nodes) if (v != problem.depot) load += problem.nodes[v].demand;
    return load;
};

    VehiclesRoutes child;
    child.routes  = build_routes_from_seq_cheap_append(C, problem);
    soft_repair_last_relocate(child, problem);
    opt2(child,problem,2);
    child.fitness = evaluate_distance(child, problem);
    return child;
};
    //init
    vector<VehiclesRoutes> population = initialize_population_ga(problem, population_size);
    evaluate_population(population, problem);
    VehiclesRoutes best = best_of(population);
    double best_fitness = best.fitness;
    int stagnation = 0;

    //PĘTLA GENERACYJNA
    for (int gen = 1; ; gen++) {
        vector<VehiclesRoutes> new_population;
        new_population.reserve(population_size);

        if (params.elite) new_population.push_back(best);

        while ((int)new_population.size() < population_size) {
            int i1 = tournament_index(population, params.Tour);
            int i2 = tournament_index(population, params.Tour);
            VehiclesRoutes child = create_child_OX(population[i1], population[i2], params.Px, params.Pm);

            new_population.push_back(move(child));
        }

        
        evaluate_population(new_population, problem);
        GenStats st = compute_stats_from_population(gen, new_population);
        //append_stats_csv("ga_stats.csv", st, ';');
        //log co 10 gen
             /*
        if (gen % 10 == 0) {
            std::cout << "[GA] gen " << gen
                    << "  best="  << std::fixed << std::setprecision(3) << st.best
                    << "  mean="  << st.mean
                    << "  worst=" << st.worst
                    << std::endl;
}*/
        population.swap(new_population);

        const auto& cur_best = best_of(population);
        if (cur_best.fitness < best_fitness) {
            best = cur_best;
            best_fitness = cur_best.fitness;
            stagnation = 0;
        } else {
            stagnation++;//cz sie nie zmienia
        }

        if (should_stop(gen, stagnation, stop)) break;
    }
    //final wynik z 1 runa
    GenStats st_final = compute_stats_from_population(/*generation*/0, population);
    cout << "\n[GA] best="  << fixed << setprecision(3) << st_final.best
              << "  mean="  << st_final.mean
              << "  worst=" << st_final.worst
              << "  std="   << st_final.std_dev << endl;
    //wypisanie tras najlepszego indiv+load

        auto compute_load = [&](const auto& route) -> double {
            double load = 0.0;
            for (int v : route.nodes) {
                if (v == problem.depot) continue;
                load += problem.nodes[v].demand; // jeśli pole nazywa się inaczej, podmień tu
            }
            return load;
        };

 //std::cout << "[GA] Najlepsze trasy (fitness="<< std::fixed << std::setprecision(6) << best.fitness << ")\n";
/*
for (size_t r = 0; r < best.routes.size(); ++r) {
    const auto& route = best.routes[r];
    const double load = compute_load(route);

    std::cout << "Pojazd " << (r + 1)
              << " [load=" << std::fixed << std::setprecision(3) << load
              << " / cap=" << problem.capacity
              << (load > problem.capacity ? "  OVER" : "")
              << "]: ";

    for (size_t k = 0; k < route.nodes.size(); ++k) {
        std::cout << route.nodes[k]+1;
        if (k + 1 < route.nodes.size()) std::cout << " -> ";
    }
    std::cout << '\n';
}
std::cout << std::endl;
*/


    return best;
}


GenStats compute_stats_from_population(int generation,const vector<VehiclesRoutes>& population){
    GenStats st{generation, 0.0, 0.0, 0.0, 0.0};
    if (population.empty()) return st;

    double best = numeric_limits<double>::infinity();
    double worst = -numeric_limits<double>::infinity();
    long double sum = 0.0L;

    for (const auto& ind : population) {
        const double f = ind.fitness;
        if (f < best)  best  = f;
        if (f > worst) worst = f;
        sum += f;
    }
    const double mean = static_cast<double>(sum / population.size());

    long double sq = 0.0L;
    for (const auto& ind : population) {
        const long double diff = ind.fitness - mean;
        sq += diff * diff;
    }
    const double stddev = sqrt(static_cast<double>(sq / population.size()));
    st.best = best; st.mean = mean; st.worst = worst; st.std_dev = stddev;
    return st;
}
void append_stats_csv(const string& filename,const GenStats& s,char sep){
    const bool need_header = !filesystem::exists(filename);
    ofstream out(filename, ios::app);
    out.setf(ios::fixed);
    out << setprecision(6);

    if (need_header) {
        out << "generation" << sep << "best" << sep
            << "mean" << sep << "worst" << sep << "std\n";
    }
    out << s.generation << sep << s.best << sep
        << s.mean << sep << s.worst << sep << s.std_dev << "\n";
}
static inline bool file_exists(const string& path) {
    error_code ec;
    return filesystem::exists(path, ec);
}
//---------------------------------------------------------2-opt local search
//if a,b+c,d>a,c+b,d to ciąg wewnętrzny sie odwraca
bool two_opt_improve_route(Route& r, const cVRP& problem) {
    if (r.nodes.size() < 4) return false;
    bool improved = false;
    const auto& D = problem.distance_matrix;

    size_t n = r.nodes.size();
    for (size_t i = 1; i + 2 < n; i++) {
        for (size_t j = i + 1; j + 1 < n; j++) {
            int a = r.nodes[i - 1];
            int b = r.nodes[i];
            int c = r.nodes[j];
            int d = r.nodes[j + 1];

            double before = D[a][b] + D[c][d];
            double after  = D[a][c] + D[b][d];

            if (after + 1e-12 < before) {
                reverse(r.nodes.begin() + (ptrdiff_t)i,
                             r.nodes.begin() + (ptrdiff_t)j + 1);
                improved = true;
            }
        }
    }
    return improved;
}
void opt2(VehiclesRoutes& ind, const cVRP& problem, int max_passes) {
    for (int pass = 0; pass < max_passes; pass++) {
        bool any = false;
        for (auto& r : ind.routes) {
            if (two_opt_improve_route(r, problem)) any = true;
        }
        if (!any) break;
    }
}
//-------------------------------------------------------------------
vector<Route>
build_routes_from_seq_cheap_append(const vector<int>& seq, const cVRP& problem){
    vector<Route> routes(problem.vehicles_amount);
    const int K = problem.vehicles_amount;

    auto delta_append = [&](const Route& r, int client) -> double {
        if (r.nodes.empty()) {
            return problem.distance_matrix[problem.depot][client]
                 + problem.distance_matrix[client][problem.depot];
        } else {
            int last = r.nodes.back();
            double before = problem.distance_matrix[last][problem.depot];
            double after  = problem.distance_matrix[last][client]
                          + problem.distance_matrix[client][problem.depot];
            return after - before;
        }
    };

    int v_pref = 0;

    for (int client : seq) {
        const int dem = problem.nodes[client].demand;
        if (routes[v_pref].load + dem <= problem.capacity) {
            routes[v_pref].nodes.push_back(client);
            routes[v_pref].load += dem;
            continue;
        }

        int best_v = -1;
        double best_delta = 1e100;
        for (int v = 0; v < K; v++) {
            if (routes[v].load + dem > problem.capacity) continue;
            double dlt = delta_append(routes[v], client);
            if (dlt < best_delta) { best_delta = dlt; best_v = v; }
        }

        if (best_v != -1) {
            routes[best_v].nodes.push_back(client);
            routes[best_v].load += dem;
            v_pref = best_v;
        } else {
            routes[v_pref].nodes.push_back(client);
            routes[v_pref].load += dem;
        }
    }

    for (auto& r : routes) {
        if (!r.nodes.empty()) {
            r.nodes.insert(r.nodes.begin(), problem.depot);
            r.nodes.push_back(problem.depot);
        }
    }
    return routes;
}

//---------------------------------------------------------------------naprawa
void soft_repair_last_relocate(VehiclesRoutes& ind, const cVRP& problem, int max_moves) {
    const int K = (int)ind.routes.size();
    int moves = 0;

    for (int v = 0; v < K && moves < max_moves; v++) {
        auto& r = ind.routes[v];
        while (r.load > problem.capacity && r.nodes.size() > 2 && moves < max_moves) {
            int client = r.nodes[r.nodes.size()-2];
            int dem = problem.nodes[client].demand;

            r.nodes.erase(r.nodes.end()-2);
            r.load -= dem;

            bool placed = false;
            for (int u = 0; u < K; u++) if (u != v) {
                auto& ru = ind.routes[u];
                if (ru.load + dem <= problem.capacity) {
                    if (ru.nodes.empty()) {
                        ru.nodes = {problem.depot, client, problem.depot};
                    } else {
                        ru.nodes.insert(ru.nodes.end()-1, client);
                    }
                    ru.load += dem;
                    placed = true;
                    break;
                }
            }
            if (!placed) {
                if (r.nodes.empty()) r.nodes.push_back(problem.depot);
                r.nodes.insert(r.nodes.end()-1, client);
                r.load += dem;
                break;
            }
            moves++;
        }
    }
}
