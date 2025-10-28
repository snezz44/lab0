#include <iostream>
#include <fstream>
#include <sstream>
#include <vector>
#include <cmath>
#include <string>
#include <iomanip>
#include <algorithm>
#include <filesystem>
#include <random>
#include "cvrp_structs.hpp"  
#include "petla_generacyjna.hpp"
using namespace std;

struct RunStats {
    double best, mean, worst, stddev;
};
struct SARunStats {
    int    run_id;
    double best;
    double mean;
    double worst;
    double std_dev;
};
static inline void sa_init_csv(const string& filename) {
    namespace fs = filesystem;
    error_code ec;
    fs::remove(filename, ec);
    ofstream out(filename, ios::app);
    out << "iter;best_so_far;iter_best\n";
}

static inline void sa_append_csv(const string& filename, int iter, double best_so_far, double iter_best){
    ofstream out(filename, ios::app);
    out.setf(ios::fixed);
    out << setprecision(6)
        << iter << ';' << best_so_far << ';' << iter_best << "\n";
}

static RunStats stats_from(const vector<double>& vals) {
    RunStats s{INFINITY, 0.0, -INFINITY, 0.0};
    if (vals.empty()) { s.best = s.mean = s.worst = s.stddev = 0.0; return s; }
    long double sum = 0.0L;
    for (double v : vals) {
        if (v < s.best)  s.best  = v;
        if (v > s.worst) s.worst = v;
        sum += v;
    }
    s.mean = static_cast<double>(sum / vals.size());
    long double sq = 0.0L;
    for (double v : vals) {
        long double d = v - s.mean;
        sq += d * d;
    }
    s.stddev = sqrt(static_cast<double>(sq / vals.size()));
    return s;
}

cVRP load_vrp_file(const string& filepath) {
    cVRP problem;
    ifstream infile(filepath);
    string line;
    string section;

    if (!infile.is_open()) {
        throw runtime_error("blad otwierania pliku " + filepath);
    }
    while (getline(infile, line)) {
        if (line.empty() || line == "EOF") continue;

        istringstream iss(line);
        if (line.find("NAME") == 0) {
            getline(iss, line, ':');
            getline(iss, problem.name);
            problem.name.erase(0, problem.name.find_first_not_of(" \t"));
            size_t k_pos = problem.name.rfind('k');
            problem.vehicles_amount = stoi(problem.name.substr(k_pos + 1));
        } else if (line.find("CAPACITY") == 0) {
            getline(iss, line, ':');
            getline(iss, line);
            problem.capacity = stoi(line);
        } else if (line.find("NODE_COORD_SECTION") == 0) {
            section = "NODE_COORD";
        } else if (line.find("DEMAND_SECTION") == 0) {
            section = "DEMAND";
        } else if (line.find("DEPOT_SECTION") == 0) {
            section = "DEPOT";
        } else if (section == "DEPOT") {
            int depot_id;
            iss >> depot_id;
            if (depot_id == -1) {
                section.clear();
            } else {
                problem.depot = depot_id - 1;
            }
        }
         else {
            if (section == "NODE_COORD") {
                int id; double x, y;
                iss >> id >> x >> y;
                problem.nodes.push_back({id, x, y, 0}); //demand 0 bo dopiero po tym jest demand
            } else if (section == "DEMAND") {
                int id, demand;
                iss >> id >> demand;
                problem.nodes[id - 1].demand = demand; // id od 1
            }
        }
    }
    problem.create_distance_matrix();
    return problem;
}

VehiclesRoutes greedy_alg(const cVRP& problem) {
    const int n = (int)problem.nodes.size();
    const int depot = problem.depot;

    vector<int> clients;
    clients.reserve(n - 1);
    for (int i = 0; i < n; i++) if (i != depot) clients.push_back(i);

    VehiclesRoutes best_overall;
    double best_fit = numeric_limits<double>::infinity();

    vector<double> fits;
    fits.reserve(clients.size());

    for (int seed_client : clients) {
        vector<bool> served(n, false);
        served[depot] = true;

        VehiclesRoutes sol;
        sol.routes.resize(problem.vehicles_amount);

        for (int v = 0; v < problem.vehicles_amount; v++) {
            Route& r = sol.routes[v];
            r.load = 0;
            int current = depot;

            if (v == 0) {
                int dem = problem.nodes[seed_client].demand;
                if (!served[seed_client] && dem <= problem.capacity) {
                    r.nodes.push_back(seed_client);
                    r.load  += dem;
                    served[seed_client] = true;
                    current = seed_client;
                }
            }

            while (true) {
                int best = -1;
                double bestDist = 1e100;
                for (int j = 0; j < n; j++) {
                    if (served[j] || j == depot) continue;
                    int dem = problem.nodes[j].demand;
                    if (r.load + dem > problem.capacity) continue;
                    double d = problem.distance_matrix[current][j];
                    if (d < bestDist) { bestDist = d; best = j; }
                }
                if (best == -1) break;
                r.nodes.push_back(best);
                r.load += problem.nodes[best].demand;
                served[best] = true;
                current = best;
            }

            if (!r.nodes.empty()) {
                r.nodes.insert(r.nodes.begin(), depot);
                r.nodes.push_back(depot);
            }
        }

        sol.fitness = evaluate_distance(sol, problem);
        fits.push_back(sol.fitness);

        if (sol.fitness < best_fit) {
            best_fit = sol.fitness;
            best_overall = move(sol);
        }
    }

    double best = numeric_limits<double>::infinity();
    double worst = -numeric_limits<double>::infinity();
    long double sum = 0.0L;
    for (double f : fits) {
        if (f < best)  best  = f;
        if (f > worst) worst = f;
        sum += f;
    }
    double mean = (fits.empty() ? 0.0 : (double)(sum / fits.size()));
    long double sq = 0.0L;
    for (double f : fits) {
        long double d = f - mean;
        sq += d * d;
    }
    double stddev = (fits.empty() ? 0.0 : sqrt((double)(sq / fits.size())));

    std::cout << "\n[GREEDY] best="  << fixed << setprecision(6) << best
              << "  mean="  << mean
              << "  worst=" << worst
              << "  std="   << stddev << "\n";

    return best_overall;
}

VehiclesRoutes simulated_annealing(const cVRP& problem,int iters,double T0,double alpha,const string& csv_file = "sa_runs.csv"){
    mt19937 rng(random_device{}());
    uniform_real_distribution<double> U(0.0, 1.0);

    
  // --- losowy start: permutacja klientów (bez depotu)
    std::vector<int> cur;
    cur.reserve(problem.nodes.size() - 1);
    for (int i = 0; i < (int)problem.nodes.size(); i++)
        if (i != problem.depot) cur.push_back(i);
    std::shuffle(cur.begin(), cur.end(), rng);

    // zapamiętaj sekwencję najlepszego
    std::vector<int> bestSeq = cur;

    // --- budowa rozwiązania z sekwencji + ocena
    auto build_eval = [&](const std::vector<int>& seq) {
        VehiclesRoutes ind;
        ind.routes = build_routes_from_seq_cheap_append(seq, problem);
        soft_repair_last_relocate(ind, problem, 32);
        opt2(ind, problem, 1);
        ind.fitness = evaluate_distance(ind, problem);
        return ind;
    };

    // --- sąsiad: pojedynczy SWAP (niewielki krok)
    auto mutate_swap = [&](std::vector<int>& seq) {
        const int n = (int)seq.size();
        if (n < 2) return;
        int i = std::uniform_int_distribution<int>(0, n - 1)(rng);
        int j = std::uniform_int_distribution<int>(0, n - 1)(rng);
        if (i == j) j = (j + 1) % n;
        std::swap(seq[i], seq[j]);
    };

    VehiclesRoutes curSol  = build_eval(cur);
    VehiclesRoutes bestSol = curSol;

    sa_init_csv(csv_file);

    std::vector<double> iter_bests;
    iter_bests.reserve(std::max(1, iters));

    double best_so_far = curSol.fitness;
    double T = T0;

    for (int k = 0; k < iters; k++) {
        // zachowaj sekwencję sprzed kroku (do poprawnego mapowania na beforeSol)
        std::vector<int> cur_before = cur;

           //fifty fifty tzw
        vector<int> nxt = cur;
        //if (U(rng) < 0.5) {
            //inwersja
            /*
            int i = uniform_int_distribution<int>(0, (int)nxt.size()-1)(rng);
            int j = uniform_int_distribution<int>(0, (int)nxt.size()-1)(rng);
            if (i > j) swap(i, j);
            if (i != j) reverse(nxt.begin()+i, nxt.begin()+j+1);
            */
            //swap
            mutate_swap(nxt);
            //}
        VehiclesRoutes beforeSol = curSol;
        VehiclesRoutes cand      = build_eval(nxt);
        double df = cand.fitness - curSol.fitness;

        // --- kryterium akceptacji Metropolisa
        if (df <= 0.0 || U(rng) < std::exp(-df / T)) {
            cur    = std::move(nxt);
            curSol = std::move(cand);
        }

        // --- log iteracyjny i najlepszy w historii
        bool take_before = (beforeSol.fitness <= cand.fitness);
        const VehiclesRoutes& iter_best_ind = take_before ? beforeSol : cand;
        double iter_best = iter_best_ind.fitness;
        if (iter_best < best_so_far) best_so_far = iter_best;

        if (iter_best_ind.fitness < bestSol.fitness) {
            bestSol = iter_best_ind;
            bestSeq = take_before ? cur_before : cur;  
        }

        iter_bests.push_back(iter_best);
        //sa_append_csv(csv_file, k+1, best_so_far, iter_best);

        // --- schładzanie
        T *= alpha;
        // if (T < 1e-6) T = 1e-6;
    }

    // --- statystyki z przebiegu
    const double best  = *std::min_element(iter_bests.begin(), iter_bests.end());
    const double worst = *std::max_element(iter_bests.begin(), iter_bests.end());
    const double avg   = std::accumulate(iter_bests.begin(), iter_bests.end(), 0.0)
                       / std::max<size_t>(1, iter_bests.size());

    double sqsum = 0.0;
    for (double x : iter_bests) {
        double d = x - avg;
        sqsum += d * d;
    }
    const double stddev = std::sqrt(sqsum / std::max<size_t>(1, iter_bests.size())); // populacyjne std

    std::cout << std::fixed << std::setprecision(6)
              << "[SA] best="  << best
              << "  mean="     << avg
              << "  worst="    << worst
              << "  std="      << stddev
              << std::endl;

    // --- ODBUDUJ najlepsze rozwiązanie z zapamiętanej permutacji i wypisz trasy z ładunkiem
    VehiclesRoutes printable = build_eval(bestSeq);
    auto compute_load = [&](const auto& route) -> double {
        double load = 0.0;
        for (int v : route.nodes) {
            if (v == problem.depot) continue;
            load += problem.nodes[v].demand;
        }
        return load;
    };
/*
    std::cout << "[SA] Najlepsze trasy (fitness="
              << std::fixed << std::setprecision(6) << printable.fitness << ")\n";

    for (size_t r = 0; r < printable.routes.size(); ++r) {
        const auto& route = printable.routes[r];
        const double load = compute_load(route);

        std::cout << "Pojazd " << (r + 1)
                  << " [load=" << std::fixed << std::setprecision(2) << load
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
    // zwróć spójny obiekt (z trasami); opcjonalnie: return printable;
    bestSol = std::move(printable);
    return bestSol;
}

VehiclesRoutes random_alg(const cVRP& problem, int trials) {
    mt19937 rng(random_device{}());

    vector<int> clients;
    clients.reserve(problem.nodes.size()-1);
    for (int i = 0; i < (int)problem.nodes.size(); i++)
        if (i != problem.depot) clients.push_back(i);

    VehiclesRoutes best; best.fitness = numeric_limits<double>::infinity();
    vector<double> fits;
    fits.reserve(trials);

    for (int t = 0; t < trials; t++) {
        shuffle(clients.begin(), clients.end(), rng);

        VehiclesRoutes ind;
        ind.routes = build_routes_from_seq_cheap_append(clients, problem);
        soft_repair_last_relocate(ind, problem);
        //polish_2opt(ind, problem, 1);
        ind.fitness = evaluate_distance(ind, problem);

        fits.push_back(ind.fitness);
        if (ind.fitness < best.fitness) best = move(ind);
    }

    RunStats st = stats_from(fits);
    std::cout << "\n[RANDOM] best=" << fixed << setprecision(6) << st.best
              << "  mean=" << st.mean
              << "  worst=" << st.worst
              << "  std=" << st.stddev << "\n"<<"\n";
    return best;
}


int main() {
    try {
        cVRP problem = load_vrp_file("C:/Users/karol/Documents/magister/AOIN_ST2/lab0/A/A-n60-k9.vrp");
        //C:/Users/karol/Documents/magister/AOIN_ST2/lab0/A/A-n32-k5.vrp
        //C:/Users/karol/Documents/magister/AOIN_ST2/lab0/toy_instance.vrp
        GAParams GAparams;
        GAparams.Tour = 5;
        GAparams.Pm = 0.015;
        GAparams.Px = 0.70;
        GAparams.elite = true;
        const int population_size = 150;
        stop_GA stop;
        stop.max_generations = 1000;
        stop.patience = stop.max_generations;
        GAparams.mutation = MutationType::Swap;
        int gens   = max(1, stop.max_generations);
        int trials = gens * max(1, population_size);
        //VehiclesRoutes greedy_best = greedy_alg(problem);
        //VehiclesRoutes best_rand = random_alg(problem, trials);
        //VehiclesRoutes counter_ga;
        //VehiclesRoutes counter_sa;
        int runs = 10;
        for (int i = 0; i < runs; i++){
        //VehiclesRoutes best_ga = run_ga(problem, population_size, stop, GAparams);
        VehiclesRoutes best_sa = simulated_annealing(problem, trials, 50000.0, 0.99, "sa_runs.csv");
        //counter_ga.fitness += best_ga.fitness;
        //counter_sa.fitness += best_sa.fitness;
        }
        //cout << "ga/runs = " << counter_ga.fitness/runs << endl;
        //cout << "sa/runs = " << counter_sa.fitness/runs << endl;

    } catch (const exception& e) {
        cerr << "blad: " << e.what() << endl;
    }
    return 0;
}
