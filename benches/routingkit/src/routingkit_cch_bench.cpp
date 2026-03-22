#include <routingkit/customizable_contraction_hierarchy.h>
#include <metis.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <limits>
#include <optional>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

using namespace RoutingKit;

namespace {

using Clock = std::chrono::steady_clock;
using Micros = std::chrono::microseconds;

struct DimacsGraph {
    std::vector<unsigned> tail;
    std::vector<unsigned> head;
    std::vector<unsigned> weight;
    std::vector<float> latitude;
    std::vector<float> longitude;
};

struct BenchConfig {
    std::string gr_path;
    std::string co_path;
    unsigned query_runs = 1000;
    unsigned path_runs = 200;
    unsigned customize_runs = 20;
    unsigned partial_runs = 50;
    unsigned random_query_count = 128;
    unsigned random_seed = 42;
    unsigned source = 0;
    std::optional<unsigned> target;
    std::optional<unsigned> thread_count;
    bool filter_always_inf_arcs = false;
    bool run_parallel_customize = true;
    bool run_partial_customize = true;
};

struct Stats {
    double avg_us = 0.0;
    long long min_us = 0;
    long long max_us = 0;
};

struct QueryPair {
    unsigned source;
    unsigned target;
};

struct ScopedTimer {
    Clock::time_point start = Clock::now();

    long long elapsed_us() const {
        return std::chrono::duration_cast<Micros>(Clock::now() - start).count();
    }
};

[[nodiscard]] bool has_flag(int argc, char** argv, std::string_view flag) {
    for (int i = 1; i < argc; ++i) {
        if (argv[i] == flag) {
            return true;
        }
    }
    return false;
}

[[nodiscard]] std::optional<std::string> get_option(int argc, char** argv, std::string_view name) {
    for (int i = 1; i + 1 < argc; ++i) {
        if (argv[i] == name) {
            return std::string(argv[i + 1]);
        }
    }
    return std::nullopt;
}

[[nodiscard]] unsigned parse_u32(std::string_view value, std::string_view name) {
    size_t pos = 0;
    const auto parsed = std::stoul(std::string(value), &pos, 10);
    if (pos != value.size()) {
        throw std::runtime_error("Invalid unsigned integer for " + std::string(name) + ": " + std::string(value));
    }
    if (parsed > std::numeric_limits<unsigned>::max()) {
        throw std::runtime_error("Value out of range for " + std::string(name) + ": " + std::string(value));
    }
    return static_cast<unsigned>(parsed);
}

[[nodiscard]] BenchConfig parse_args(int argc, char** argv) {
    BenchConfig cfg;

    const auto gr = get_option(argc, argv, "--gr");
    const auto co = get_option(argc, argv, "--co");
    if (!gr || !co) {
        throw std::runtime_error(
            "Usage: routingkit_cch_bench --gr <path> --co <path> "
            "[--query-runs <n>] [--path-runs <n>] [--customize-runs <n>] "
            "[--partial-runs <n>] [--source <id>] [--target <id>] "
            "[--random-query-count <n>] [--random-seed <n>] [--threads <n>] "
            "[--filter-always-inf-arcs] [--skip-parallel-customize] [--skip-partial-customize]"
        );
    }

    cfg.gr_path = *gr;
    cfg.co_path = *co;

    if (const auto value = get_option(argc, argv, "--query-runs")) {
        cfg.query_runs = parse_u32(*value, "--query-runs");
    }
    if (const auto value = get_option(argc, argv, "--path-runs")) {
        cfg.path_runs = parse_u32(*value, "--path-runs");
    }
    if (const auto value = get_option(argc, argv, "--customize-runs")) {
        cfg.customize_runs = parse_u32(*value, "--customize-runs");
    }
    if (const auto value = get_option(argc, argv, "--partial-runs")) {
        cfg.partial_runs = parse_u32(*value, "--partial-runs");
    }
    if (const auto value = get_option(argc, argv, "--random-query-count")) {
        cfg.random_query_count = parse_u32(*value, "--random-query-count");
    }
    if (const auto value = get_option(argc, argv, "--random-seed")) {
        cfg.random_seed = parse_u32(*value, "--random-seed");
    }
    if (const auto value = get_option(argc, argv, "--source")) {
        cfg.source = parse_u32(*value, "--source");
    }
    if (const auto value = get_option(argc, argv, "--target")) {
        cfg.target = parse_u32(*value, "--target");
    }
    if (const auto value = get_option(argc, argv, "--threads")) {
        cfg.thread_count = parse_u32(*value, "--threads");
    }

    cfg.filter_always_inf_arcs = has_flag(argc, argv, "--filter-always-inf-arcs");
    cfg.run_parallel_customize = !has_flag(argc, argv, "--skip-parallel-customize");
    cfg.run_partial_customize = !has_flag(argc, argv, "--skip-partial-customize");
    return cfg;
}

[[nodiscard]] std::pair<unsigned, unsigned> parse_gr_header(const std::string& line) {
    std::istringstream in(line);
    std::string p;
    std::string sp;
    unsigned node_count = 0;
    unsigned arc_count = 0;
    if (!(in >> p >> sp >> node_count >> arc_count) || p != "p" || sp != "sp") {
        throw std::runtime_error("Invalid DIMACS .gr header: " + line);
    }
    return {node_count, arc_count};
}

[[nodiscard]] unsigned parse_co_header(const std::string& line) {
    std::istringstream in(line);
    std::string p;
    std::string aux;
    std::string sp;
    std::string co;
    unsigned node_count = 0;
    if (!(in >> p >> aux >> sp >> co >> node_count) || p != "p" || aux != "aux" || sp != "sp" || co != "co") {
        throw std::runtime_error("Invalid DIMACS .co header: " + line);
    }
    return node_count;
}

[[nodiscard]] DimacsGraph load_dimacs(const std::string& gr_path, const std::string& co_path) {
    std::ifstream co_file(co_path);
    if (!co_file) {
        throw std::runtime_error("Failed to open .co file: " + co_path);
    }

    std::string line;
    unsigned coord_node_count = 0;
    while (std::getline(co_file, line)) {
        if (!line.empty() && line[0] != 'c') {
            coord_node_count = parse_co_header(line);
            break;
        }
    }
    if (coord_node_count == 0) {
        throw std::runtime_error("Missing DIMACS .co header in " + co_path);
    }

    DimacsGraph graph;
    graph.latitude.resize(coord_node_count);
    graph.longitude.resize(coord_node_count);
    std::vector<bool> seen(coord_node_count, false);

    while (std::getline(co_file, line)) {
        if (line.empty() || line[0] == 'c') {
            continue;
        }
        std::istringstream in(line);
        std::string v;
        unsigned node = 0;
        long long lon = 0;
        long long lat = 0;
        if (!(in >> v >> node >> lon >> lat) || v != "v" || node == 0 || node > coord_node_count) {
            throw std::runtime_error("Invalid DIMACS .co row: " + line);
        }
        const unsigned idx = node - 1;
        graph.longitude[idx] = static_cast<float>(static_cast<double>(lon) / 1000000.0);
        graph.latitude[idx] = static_cast<float>(static_cast<double>(lat) / 1000000.0);
        seen[idx] = true;
    }

    for (unsigned i = 0; i < coord_node_count; ++i) {
        if (!seen[i]) {
            throw std::runtime_error("Missing coordinates for node " + std::to_string(i));
        }
    }

    std::ifstream gr_file(gr_path);
    if (!gr_file) {
        throw std::runtime_error("Failed to open .gr file: " + gr_path);
    }

    unsigned graph_node_count = 0;
    while (std::getline(gr_file, line)) {
        if (!line.empty() && line[0] != 'c') {
            const auto [node_count, arc_count] = parse_gr_header(line);
            graph_node_count = node_count;
            graph.tail.reserve(arc_count);
            graph.head.reserve(arc_count);
            graph.weight.reserve(arc_count);
            break;
        }
    }
    if (graph_node_count == 0) {
        throw std::runtime_error("Missing DIMACS .gr header in " + gr_path);
    }
    if (graph_node_count != coord_node_count) {
        throw std::runtime_error("Node count mismatch between .gr and .co");
    }

    struct Edge {
        unsigned tail;
        unsigned head;
        unsigned weight;
    };
    std::vector<Edge> edges;
    edges.reserve(graph.weight.capacity());

    while (std::getline(gr_file, line)) {
        if (line.empty() || line[0] == 'c') {
            continue;
        }
        std::istringstream in(line);
        std::string a;
        unsigned tail = 0;
        unsigned head = 0;
        unsigned weight = 0;
        if (!(in >> a >> tail >> head >> weight) || a != "a" || tail == 0 || head == 0) {
            throw std::runtime_error("Invalid DIMACS .gr row: " + line);
        }
        edges.push_back({tail - 1, head - 1, weight});
    }

    std::sort(edges.begin(), edges.end(), [](const Edge& lhs, const Edge& rhs) {
        return std::tie(lhs.tail, lhs.head, lhs.weight) < std::tie(rhs.tail, rhs.head, rhs.weight);
    });

    for (const auto& edge : edges) {
        if (!graph.tail.empty() && graph.tail.back() == edge.tail && graph.head.back() == edge.head) {
            graph.weight.back() = std::min(graph.weight.back(), edge.weight);
        } else {
            graph.tail.push_back(edge.tail);
            graph.head.push_back(edge.head);
            graph.weight.push_back(edge.weight);
        }
    }

    return graph;
}

[[nodiscard]] std::vector<unsigned> compute_metis_order(const DimacsGraph& graph) {
    const size_t n = graph.latitude.size();
    std::vector<std::vector<idx_t>> temp_adj(n);
    for (size_t i = 0; i < graph.tail.size(); ++i) {
        const auto u = static_cast<size_t>(graph.tail[i]);
        const auto v = static_cast<size_t>(graph.head[i]);
        if (u == v) {
            continue;
        }
        temp_adj[u].push_back(static_cast<idx_t>(v));
        temp_adj[v].push_back(static_cast<idx_t>(u));
    }

    std::vector<idx_t> xadj;
    std::vector<idx_t> adjncy;
    xadj.reserve(n + 1);
    xadj.push_back(0);

    for (auto& neighbors : temp_adj) {
        std::sort(neighbors.begin(), neighbors.end());
        neighbors.erase(std::unique(neighbors.begin(), neighbors.end()), neighbors.end());
        adjncy.insert(adjncy.end(), neighbors.begin(), neighbors.end());
        xadj.push_back(static_cast<idx_t>(adjncy.size()));
    }

    std::vector<idx_t> perm(n, 0);
    std::vector<idx_t> iperm(n, 0);
    idx_t nvtxs = static_cast<idx_t>(n);
    const int status = METIS_NodeND(
        &nvtxs,
        xadj.data(),
        adjncy.data(),
        nullptr,
        nullptr,
        perm.data(),
        iperm.data()
    );
    if (status != METIS_OK) {
        throw std::runtime_error("METIS_NodeND failed with status " + std::to_string(status));
    }

    std::vector<unsigned> order(n);
    for (size_t i = 0; i < n; ++i) {
        order[i] = static_cast<unsigned>(perm[i]);
    }
    return order;
}

[[nodiscard]] std::vector<QueryPair> make_random_queries(unsigned node_count, unsigned query_count, unsigned seed) {
    std::mt19937 rng(seed);
    std::uniform_int_distribution<unsigned> dist(0, node_count - 1);
    std::vector<QueryPair> queries;
    queries.reserve(query_count);
    while (queries.size() < query_count) {
        const unsigned s = dist(rng);
        const unsigned t = dist(rng);
        if (s != t) {
            queries.push_back({s, t});
        }
    }
    return queries;
}

template <class Fn>
[[nodiscard]] Stats sample_us(unsigned runs, const Fn& fn) {
    if (runs == 0) {
        return {};
    }

    long long min_us = std::numeric_limits<long long>::max();
    long long max_us = 0;
    long long sum_us = 0;

    for (unsigned i = 0; i < runs; ++i) {
        const auto start = Clock::now();
        fn(i);
        const auto elapsed = std::chrono::duration_cast<Micros>(Clock::now() - start).count();
        min_us = std::min(min_us, elapsed);
        max_us = std::max(max_us, elapsed);
        sum_us += elapsed;
    }

    return {
        static_cast<double>(sum_us) / static_cast<double>(runs),
        min_us,
        max_us,
    };
}

void print_stats(const std::string& label, const Stats& stats) {
    std::cout << label
              << ": avg=" << stats.avg_us << "us"
              << " min=" << stats.min_us << "us"
              << " max=" << stats.max_us << "us"
              << '\n';
}

void ensure_query_result(unsigned distance) {
    volatile unsigned sink = distance;
    (void)sink;
}

void ensure_path_result(const std::vector<unsigned>& path) {
    volatile size_t sink = path.size();
    (void)sink;
}

} // namespace

int main(int argc, char** argv) {
    try {
        const BenchConfig cfg = parse_args(argc, argv);

        std::cout << "Loading DIMACS graph...\n";
        ScopedTimer load_timer;
        DimacsGraph graph = load_dimacs(cfg.gr_path, cfg.co_path);
        const long long load_us = load_timer.elapsed_us();
        const unsigned node_count = static_cast<unsigned>(graph.latitude.size());
        const unsigned arc_count = static_cast<unsigned>(graph.head.size());

        if (cfg.source >= node_count) {
            throw std::runtime_error("--source is out of range");
        }
        const unsigned target = cfg.target.value_or(node_count - 1);
        if (target >= node_count) {
            throw std::runtime_error("--target is out of range");
        }

        std::cout << "Graph loaded: nodes=" << node_count << " arcs=" << arc_count << " load_us=" << load_us << '\n';

        std::cout << "Computing METIS order...\n";
        ScopedTimer order_timer;
        std::vector<unsigned> order = compute_metis_order(graph);
        const long long order_us = order_timer.elapsed_us();
        std::cout << "METIS_order_us=" << order_us << '\n';

        std::cout << "Building RoutingKit CCH...\n";
        ScopedTimer cch_timer;
        CustomizableContractionHierarchy cch(
            order,
            graph.tail,
            graph.head,
            [](const std::string&) {},
            cfg.filter_always_inf_arcs
        );
        const long long cch_build_us = cch_timer.elapsed_us();
        std::cout << "CCH_build_us=" << cch_build_us
                  << " cch_arc_count=" << cch.cch_arc_count()
                  << '\n';

        std::cout << "Customizing metric...\n";
        ScopedTimer customize_timer;
        CustomizableContractionHierarchyMetric metric(cch, graph.weight);
        metric.customize();
        const long long customize_us = customize_timer.elapsed_us();
        std::cout << "Customize_us=" << customize_us << '\n';

        const long long init_us = order_us + cch_build_us + customize_us;
        std::cout << "Initialization_us=" << init_us << " (METIS + build + first customize)\n";

        #ifdef _OPENMP
        if (cfg.run_parallel_customize) {
            std::cout << "Preparing parallel customization...\n";
            ScopedTimer setup_timer;
            CustomizableContractionHierarchyParallelization parallel(cch);
            const long long parallel_setup_us = setup_timer.elapsed_us();

            CustomizableContractionHierarchyMetric parallel_metric(cch, graph.weight);
            ScopedTimer parallel_timer;
            if (cfg.thread_count) {
                parallel.customize(parallel_metric, *cfg.thread_count);
            } else {
                parallel.customize(parallel_metric);
            }
            const long long parallel_customize_us = parallel_timer.elapsed_us();

            std::cout << "Parallel_setup_us=" << parallel_setup_us << '\n';
            std::cout << "Parallel_customize_us=" << parallel_customize_us << '\n';
        }
        #else
        if (cfg.run_parallel_customize) {
            std::cout << "Parallel customization skipped: benchmark binary was built without OpenMP.\n";
        }
        #endif

        CustomizableContractionHierarchyQuery query(metric);
        const auto random_queries = make_random_queries(node_count, cfg.random_query_count, cfg.random_seed);

        const Stats single_distance = sample_us(cfg.query_runs, [&](unsigned) {
            const unsigned distance = query.reset().add_source(cfg.source).add_target(target).run().get_distance();
            ensure_query_result(distance);
        });
        print_stats("single_pair_distance_query", single_distance);

        const Stats single_path = sample_us(cfg.path_runs, [&](unsigned) {
            query.reset().add_source(cfg.source).add_target(target).run();
            const auto path = query.get_node_path();
            ensure_path_result(path);
        });
        print_stats("single_pair_query_plus_node_path", single_path);

        const Stats random_distance = sample_us(cfg.query_runs, [&](unsigned i) {
            const auto& pair = random_queries[i % random_queries.size()];
            const unsigned distance = query.reset().add_source(pair.source).add_target(pair.target).run().get_distance();
            ensure_query_result(distance);
        });
        print_stats("random_distance_query", random_distance);

        const unsigned update_arc = 0;
        const unsigned base_weight = graph.weight.at(update_arc);

        CustomizableContractionHierarchyMetric full_update_metric(cch, graph.weight);
        full_update_metric.customize();
        const Stats full_recust = sample_us(cfg.customize_runs, [&](unsigned i) {
            graph.weight[update_arc] = base_weight + 10 + (i & 1U);
            full_update_metric.reset(graph.weight).customize();
            ensure_query_result(full_update_metric.forward.front());
        });
        graph.weight[update_arc] = base_weight;
        print_stats("full_recustomize_after_weight_change", full_recust);

        if (cfg.run_partial_customize) {
            CustomizableContractionHierarchyMetric partial_metric(cch, graph.weight);
            partial_metric.customize();
            CustomizableContractionHierarchyPartialCustomization partial(cch);

            const Stats partial_recust = sample_us(cfg.partial_runs, [&](unsigned i) {
                graph.weight[update_arc] = base_weight + 10 + (i & 1U);
                partial.reset().update_arc(update_arc).customize(partial_metric);
                ensure_query_result(partial_metric.forward.front());
            });
            graph.weight[update_arc] = base_weight;
            print_stats("partial_customize_single_arc", partial_recust);
        }

        std::cout << "RESULT initialization_us=" << init_us << '\n';
        std::cout << "RESULT metis_order_us=" << order_us << '\n';
        std::cout << "RESULT cch_build_us=" << cch_build_us << '\n';
        std::cout << "RESULT customize_us=" << customize_us << '\n';
        std::cout << "RESULT single_pair_distance_avg_us=" << single_distance.avg_us << '\n';
        std::cout << "RESULT single_pair_query_plus_node_path_avg_us=" << single_path.avg_us << '\n';
        std::cout << "RESULT random_distance_avg_us=" << random_distance.avg_us << '\n';
        std::cout << "RESULT full_recustomize_avg_us=" << full_recust.avg_us << '\n';
    } catch (const std::exception& err) {
        std::cerr << "routingkit_cch_bench failed: " << err.what() << '\n';
        return 1;
    }

    return 0;
}