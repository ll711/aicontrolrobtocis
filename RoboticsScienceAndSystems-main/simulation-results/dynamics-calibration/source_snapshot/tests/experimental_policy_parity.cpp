#include "experimental_tree2_policy.hpp"
#include <iostream>
#include <iomanip>
int main() {
    int mask,raw,action,pl,pr;float gain;double angle,goal,remaining;
    std::cout<<std::setprecision(17);
    while(std::cin>>mask>>gain>>raw>>action>>angle>>pl>>pr>>goal>>remaining) {
        auto c=experimental_tree2::command(action,angle,pl,pr,goal,remaining,mask,gain,raw!=0);
        std::cout<<c.first<<' '<<c.second<<'\n';
    }
}
