#pragma once
// Desktop experimental mirror only. Never included by the firmware sources.
#include "Tree2ControlPolicy.h"
#include <algorithm>
#include <cmath>
#include <utility>

namespace experimental_tree2 {
inline float interpolate(float angle,bool anchor) {
    using namespace tree2_measured;
    if(angle<=LEAVES[0].center)return LEAVES[0].difference;
    if(angle>=LEAVES[LEAF_COUNT-1].center)return LEAVES[LEAF_COUNT-1].difference;
    auto index=leafIndex(angle);
    if(angle<LEAVES[index].center)--index;
    auto a=LEAVES[index],b=LEAVES[index+1];
    if(anchor && a.center<0 && b.center>0) {
        if(angle<0)b={};else a={};
    }
    return a.difference+(angle-a.center)/(b.center-a.center)*(b.difference-a.difference);
}
inline float difference(float angle,int signal,int pl,int pr,int mask,float gain) {
    using namespace tree2_measured;
    if(signal<0)return predict(angle,-1,static_cast<int16_t>(pl),static_cast<int16_t>(pr));
    float magnitude=std::abs(angle),sign=angle>0?-1.f:1.f;
    if((mask&4) && magnitude<=DEADBAND_RAD)return 0;
    float value=(mask&1)?interpolate(angle,(mask&2)!=0):LEAVES[leafIndex(angle)].difference;
    value=sign*std::max(0.f,sign*value)*gain;
    if(mask&8)value=sign*std::min(std::abs(value),90.f*std::max(0.f,magnitude-DEADBAND_RAD));
    return value;
}
inline int pwm(double x) {return static_cast<int>(std::lround(std::clamp(x,-100.,100.)));}
inline std::pair<int,int> command(int action,double angle,int pl,int pr,double goal,double remaining,int mask,float gain,bool raw) {
    using namespace tree2_measured;
    if(action==3)return {0,0};
    constexpr double pi=3.14159265358979323846;
    double a=std::fmod(angle,2*pi);if(a<=-pi)a+=2*pi;if(a>pi)a-=2*pi;
    if(action==2) {double turn=std::clamp(45*a,-35.,35.);return {pwm(turn),pwm(-turn)};}
    int signal=action==0?1:-1;
    float af=static_cast<float>(a);
    float diff=raw && signal>0?LEAVES[leafIndex(af)].difference:difference(af,signal,pl,pr,mask,gain);
    float reference=raw?LEAVES[leafIndex(af)].difference:difference(af,signal,pl,pr,mask,1.f);
    double base=(signal>0?45:-35)*std::clamp(std::cos(a),0.,1.)*std::clamp(std::max(goal,remaining)/.02,0.,1.);
    if(signal>0 && (mask&16))base*=forwardSpeedScale(af,reference);
    double limit=2*(100-std::abs(base)),d=std::clamp(static_cast<double>(diff),-limit,limit);
    return {pwm(base-d/2),pwm(base+d/2)};
}
}
