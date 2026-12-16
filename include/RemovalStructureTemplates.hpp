#ifndef EFR_ILS_REMOVAL_STRUCTURE_TEMPLATES_HPP
#define EFR_ILS_REMOVAL_STRUCTURE_TEMPLATES_HPP

#include <array>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>
#include <vector>

// Six removal templates evaluated on the same randomly selected actual routes.
class RemovalStructureTemplates {
public:
    static constexpr int template_count = 6;
    struct ActionSet {
        std::array<std::vector<int>,template_count> take;
        std::vector<int> classes;

        void add(int template_index, std::vector<int> quota) {
            if (quota.empty()) return;
            take[template_index] = std::move(quota);
            // Compare counts in actual host order.
            for (int previous : classes)
                if (take[template_index] == take[previous]) return;
            classes.push_back(template_index);
        }
        // Restrict the menu to templates whose mask bit is set (63 = all six, a no-op).
        ActionSet masked(unsigned mask) const {
            ActionSet result;
            for (int a=0;a<template_count;++a)
                if ((mask>>a)&1u) result.add(a, take[a]);
            return result;
        }
    };

    // cap_len follows the actual selected route order: never sort or rematch.
    // 0/1/2: balanced 25/50/75%; 3: linear 20..70%; 4: alternating 70/30%;
    // 5: exponential 80%,40%,20%,10%,... subject to each actual route's cap.
    static std::vector<int> allocation(int route_count, int template_index,
                                      const std::vector<std::pair<int,int>> &cap_len) {
        if (template_index<0 || template_index>=template_count) throw std::invalid_argument("invalid structure template index");
        if (route_count<1 || route_count>static_cast<int>(cap_len.size())) return {};
        if (route_count==1 && (template_index==3 || template_index==4)) return {};
        std::vector<int> take;
        take.reserve(route_count);
        for (int i=0;i<route_count;++i) {
            const int cap=cap_len[i].first, len=cap_len[i].second;
            if (cap<1 || len<1 || cap>len) return {};
            long long want=0;
            switch (template_index) {
                case 0: want=static_cast<long long>(len)/4; break;
                case 1: want=static_cast<long long>(len)/2; break;
                case 2: want=3LL*len/4; break;
                case 3:
                    want=static_cast<long long>(len)*(2LL*(route_count-1)+5LL*i)
                         /(10LL*(route_count-1));
                    break;
                case 4: want=static_cast<long long>(i%2==0?7:3)*len/10; break;
                case 5:
                    // Once the quota rounds to zero, the minimum-one rule wins.
                    want=i>=31?0:4LL*len/(5LL*(1LL<<i));
                    break;
            }
            take.push_back(static_cast<int>(std::min<long long>(cap,std::max(1LL,want))));
        }
        return take;
    }

    static ActionSet actions(const std::vector<std::pair<int,int>> &selected_routes) {
        ActionSet result;
        const int r=static_cast<int>(selected_routes.size());
        for (int a=0;a<template_count;++a) result.add(a, allocation(r,a,selected_routes));
        return result;
    }
};

#endif
