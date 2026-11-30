#include "Tree1PathController.h"
#include "Tree2MotorController.h"
#include <chrono>
#include <cmath>
#include <cstdio>
using namespace tree1_embedded;
static Tree1PathController p;
int main(int argc,char**){ Point sq[]{{0,0},{0.2,0},{0.2,0.16},{0,0.16},{0,0}}; p.loadPath(sq,5);
 if(argc>1) p.setHeadingFeedback(HeadingFeedbackConfig::off());
 Output o; tree2_motor::Command c; tree2_feasibility::MotionState st; tree2_feasibility::Feedback fb; fb.valid=true; fb.left=3; fb.right=3;
 const int N=200000; double sink=0; auto t0=std::chrono::steady_clock::now();
 for(int i=0;i<N;i++){ double s=(i%720)*0.001; double x=s<0.2?s:0.2, y=s<0.2?0:(s<0.36?s-0.2:0.16); if(i%720==0) p.reset();
   p.stepAt({x,y,0.3*std::sin(i*0.01)},static_cast<unsigned long>(i)*50,o); tree2_motor::predict(o,30,30,&fb,&st,c,nullptr); sink+=c.left; }
 auto t1=std::chrono::steady_clock::now(); printf("%s: %.2f us per Tree1+Tree2 decision (desktop x86, -O2) sink=%g\n",argc>1?"supervisor off":"supervisor on ",std::chrono::duration<double,std::micro>(t1-t0).count()/N,sink); }
