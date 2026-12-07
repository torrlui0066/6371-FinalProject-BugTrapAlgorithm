// Test the actual planner bridge and wheel law against an ideal differential drive.
#include "scene.hpp"
#include <iostream>
using namespace foraging;
int main(int argc,char** argv) {
    Team team{};
    for(size_t i=0;i<team.size();++i) team[i].position=starts[i];
    Planner planner;
    planner.start(argc>1?argv[1]:"reference",7,12000);
    int ticks=0;
    for(;;) {
        State state=planner.next(team);
        if(state.finished) {
            std::cout<<argv[1]<<" steps="<<state.step<<" delivered="<<state.delivered
                     <<" uploads="<<state.uploads<<" drive_ticks="<<ticks<<"\n";
            return state.delivered==15 ? 0 : 1;
        }
        bool moving=true;
        int timeout=0;
        while(moving) {
            if(++timeout>3900) throw std::runtime_error("Route timeout");
            ++ticks;
            moving=false;
            for(auto& bot:team) {
                auto [l,r]=bot.wheels();
                double ds=(r+l)/6000.0;
                double da=(r-l)/(5.3*30);
                bot.position.x+=ds*std::cos(bot.yaw+da/2);
                bot.position.y+=ds*std::sin(bot.yaw+da/2);
                bot.yaw=std::remainder(bot.yaw+da,2*std::acos(-1.0));
                moving=moving || !bot.path.empty();
            }
            for(size_t i=0;i<team.size();++i) for(size_t j=0;j<i;++j) {
                Point a=team[i].position,b=team[j].position;
                if(std::hypot(a.x-b.x,a.y-b.y)<.074) {std::cerr<<"overlap "<<i<<" "<<j<<" step "<<state.step<<"\n";return 1;};
            }
        }
    }
}
