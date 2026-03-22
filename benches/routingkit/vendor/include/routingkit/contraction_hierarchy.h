#ifndef ROUTING_KIT_CONTRACTION_HIERARCHY_H
#define ROUTING_KIT_CONTRACTION_HIERARCHY_H

#include <routingkit/bit_vector.h>

#include <vector>

namespace RoutingKit{

class ContractionHierarchy{
public:
    struct Side{
        std::vector<unsigned>first_out;
        std::vector<unsigned>head;
        std::vector<unsigned>weight;

        BitVector is_shortcut_an_original_arc;
        std::vector<unsigned>shortcut_first_arc;
        std::vector<unsigned>shortcut_second_arc;
    };

    std::vector<unsigned>rank, order;
    Side forward, backward;
};

void check_contraction_hierarchy_for_errors(const ContractionHierarchy&ch);

} // namespace RoutingKit

#endif