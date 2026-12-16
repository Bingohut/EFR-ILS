#include "RemovalStructureTemplates.hpp"
#include <iostream>
#include <stdexcept>

static void require(bool ok,const char *message) {
    if (!ok) throw std::runtime_error(message);
}

int main() {
    try {
        using Templates = RemovalStructureTemplates;
        static_assert(Templates::template_count==6,"six removal templates required");
        const std::vector<std::pair<int,int>> four(4,{7,10});
        const std::vector<std::vector<int>> expected={
            {2,2,2,2},{5,5,5,5},{7,7,7,7},{2,3,5,7},{7,3,7,3},{7,4,2,1}};
        for (int arm=0;arm<Templates::template_count;++arm)
            require(Templates::allocation(4,arm,four)==expected[arm],"incorrect six-template quotas");

        // The previous reference/rematch path could remove 15 from a 16-customer
        // host. Quotas now use the real host, and ordering is not replaced by a
        // length-sorted reference list.
        require(Templates::allocation(1,2,{{12,16}})==std::vector<int>{12},
                "75-percent quota used another route's customer count");
        require(Templates::allocation(2,2,{{3,4},{15,20}})==std::vector<int>({3,15}),
                "actual-host order was changed");
        for (int len=2;len<=30;++len) {
            const int cap=3*len/4;
            const std::vector<std::pair<int,int>> selected(4,{cap,len});
            for (int arm=0;arm<Templates::template_count;++arm)
                for (int take:Templates::allocation(4,arm,selected))
                    require(take>=1 && take<=cap && take<len,"actual host cap was exceeded");
        }
        require(Templates::actions({}).classes.empty(),"empty selection produced an action");
        require(Templates::actions({{0,1}}).classes.empty(),"singleton route bypassed reserve");
        require(Templates::allocation(1,0,{{1,1}})==std::vector<int>{1},
                "explicitly allowed singleton removal failed");

        const auto small=Templates::actions({{1,2}});
        require(small.classes==std::vector<int>{0},"integer-identical actions were not merged");
        require(small.take[0]==small.take[1] && small.take[0]==small.take[2] &&
                small.take[0]==small.take[5] && small.take[3].empty() && small.take[4].empty(),
                "single-route stair/alternating availability or exponential alias is wrong");
        const auto single=Templates::actions({{3,4}});
        require(single.classes==std::vector<int>({0,1,2}) && single.take[2]==single.take[5],
                "single-route aliases are incorrect");
        const auto two=Templates::actions({{4,6},{4,6}});
        require(two.take[3]==std::vector<int>({1,4}) && two.take[4]==std::vector<int>({4,1})
                && two.masked((1u<<3)|(1u<<4)).classes==std::vector<int>({3,4}),
                "different actual-host actions were merged by sorting quotas");

        const auto multiple=Templates::actions(four);
        require(!multiple.classes.empty(),
                "multi-route selection produced no class");
        std::cout << "PASS: actual-host quotas, six templates, conditional aliases and unbiased class menu\n";
    } catch (const std::exception &e) {
        std::cerr << "FAIL: " << e.what() << '\n';
        return 1;
    }
}
